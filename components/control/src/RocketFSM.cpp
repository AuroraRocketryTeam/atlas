#include "RocketFSM.hpp"
#include <FlightFlags.hpp>
#include "tasks/RuntimeConfig.hpp"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include <utils.h>
#include <algorithm>
#include <cmath>

// Event queue size
static const size_t EVENT_QUEUE_SIZE = 10;
static constexpr uint32_t ACCELERATION_LOG_PERIOD_MS = 5000;
static constexpr uint8_t BURNOUT_CONFIRMATION_SAMPLES = 3;
static constexpr uint32_t FLIGHT_ESTIMATE_FRESHNESS_MS = 250;
static constexpr uint32_t LANDING_RECOVERY_TIMEOUT_MS = 60000;
static constexpr uint16_t LANDING_MIN_WINDOW_SAMPLES = 5;

namespace {
void fireActuator(gpio_num_t pin, const ActuatorConfig &config)
{
    for (uint8_t pulse = 0; pulse < config.pulse_count; ++pulse)
    {
        gpio_set_level(pin, HIGH);
        vTaskDelay(pdMS_TO_TICKS(config.pulse_duration_ms));
        gpio_set_level(pin, LOW);
    }
}
} // namespace

RocketFSM::RocketFSM(std::shared_ptr<RocketModel> rocketModel,
                     std::shared_ptr<SD> sd,
                     std::shared_ptr<RocketLogger> logger,
                     IBoardHardware* board,
                     std::shared_ptr<IGroundTestRunner> testRunner)
    : _fsmTaskHandle(nullptr), _eventQueue(nullptr), _stateMutex(nullptr),
      _currentState(RocketState::INACTIVE), _previousState(RocketState::INACTIVE),
      _stateStartTime(0), _isRunning(false), _isTransitioning(false),
      _rocketModel(rocketModel), _logger(logger), _testRunner(testRunner), _sd(sd), _board(board)
{
    LOG_INFO("FSM", "Constructor called");
    LOG_INFO("FSM", "Variables check: model=%s, SD=%s, Logger=%s",
             _rocketModel ? "OK" : "NULL",
             _sd ? "OK" : "NULL",
             _logger ? "OK" : "NULL");

    LOG_INFO("FSM", "Constructor completed");
}

RocketFSM::~RocketFSM()
{
    LOG_INFO("RocketFSM", "Destructor called");
    stop();

    // Clean up FreeRTOS objects
    if (_eventQueue)
    {
        vQueueDelete(_eventQueue);
        _eventQueue = nullptr;
    }

    if (_stateMutex)
    {
        vSemaphoreDelete(_stateMutex);
        _stateMutex = nullptr;
    }

    LOG_INFO("RocketFSM", "Destructor completed");
}

void RocketFSM::init()
{
    LOG_INFO("RocketFSM", "Initializing...");

    // Initialize watchdog timer
    esp_task_wdt_config_t config;
    config.timeout_ms = 60000;
    config.idle_core_mask = (1 << portNUM_PROCESSORS) - 1;
    config.trigger_panic = true;
    esp_task_wdt_init(&config); // 60 second timeout

    // Create FreeRTOS objects
    _eventQueue = xQueueCreate(EVENT_QUEUE_SIZE, sizeof(FSMEventData));
    if (!_eventQueue)
    {
        LOG_ERROR("RocketFSM", "ERROR: Failed to create event queue");
        return;
    }

    _stateMutex = xSemaphoreCreateMutex();
    if (!_stateMutex)
    {
        LOG_ERROR("RocketFSM", "ERROR: Failed to create state mutex");
        vQueueDelete(_eventQueue);
        _eventQueue = nullptr;
        return;
    }
    
    // Initialize managers
    LOG_INFO("RocketFSM", "Initializing TaskManager...");
    _taskManager = std::make_unique<TaskManager>(
        _rocketModel,
        _sd,
        _logger,
        _board,
        this,
        _testRunner
    );
    LOG_INFO("RocketFSM", "INITIALIZING TASKS...");
    _taskManager->initializeTasks();
    LOG_INFO("RocketFSM", "INITIALIZING TRANSITION MANAGER...");
    _transitionManager = std::make_unique<TransitionManager>();

    // Setup state machine configuration
    setupStateActions();
    setupTransitions();

    // Initialize state
    _currentState = RocketState::INACTIVE;
    _previousState = RocketState::INACTIVE;
    _stateStartTime = Utils::millis();
    SerialLogger::setStateTag(getStateString(_currentState));

    LOG_INFO("RocketFSM", "Initialization complete - Free heap: %u bytes", esp_get_free_heap_size());
}

void RocketFSM::start()
{
    LOG_INFO("RocketFSM", "Starting...");

    if (_isRunning)
    {
        LOG_WARNING("RocketFSM", "Already running");
        return;
    }

    // CRITICAL: Set _isRunning BEFORE creating task to prevent race condition
    // where the new task starts before this flag is set
    _isRunning = true;

    // Create main FSM task
    BaseType_t result = xTaskCreate(
        fsmTaskWrapper,
        "FSM_Task",
        4096,
        this,
        static_cast<UBaseType_t>(TaskPriority::TASK_REAL_TIME),
        &_fsmTaskHandle);

    if (result == pdPASS)
    {
        LOG_INFO("RocketFSM", "Started successfully");
    }
    else
    {
        // Task creation failed: revert the flag
        _isRunning = false;
        LOG_ERROR("RocketFSM", "ERROR: Failed to create FSM task");
    }
}

void RocketFSM::stop()
{
    LOG_INFO("RocketFSM", "Stopping...");

    if (!_isRunning)
    {
        LOG_WARNING("RocketFSM", "Already stopped");
        return;
    }

    // Signal task to stop
    _isRunning = false;

    // Stop all managed tasks first
    if (_taskManager)
    {
        _taskManager->stopAllTasks();
    }

    // Wait cooperatively for main FSM task to finish (up to 3 seconds)
    if (_fsmTaskHandle)
    {
        LOG_DEBUG("RocketFSM", "Waiting for FSM task to exit cooperatively...");


        TaskHandle_t localHandle = _fsmTaskHandle;
        int maxWaits = 60; // 60 * 50ms = 3000ms
        int waits = 0;


        while (waits < maxWaits)
        {
            eTaskState taskState = eTaskGetState(localHandle);


            // Task has self-deleted or is invalid
            if (taskState == eDeleted || taskState == eInvalid)
            {
                LOG_DEBUG("RocketFSM", "FSM task exited after %d ms", waits * 50);
                break;
            }


            vTaskDelay(pdMS_TO_TICKS(50));
            waits++;
        }


        // Check final state
        eTaskState finalState = eTaskGetState(localHandle);
        if (finalState != eDeleted && finalState != eInvalid)
        {
            // CRITICAL: Do NOT force delete - this causes mutex deadlock
            LOG_ERROR("RocketFSM", "FSM task FAILED to exit after %d ms - SYSTEM MAY BE UNSTABLE", maxWaits * 50);
            LOG_ERROR("RocketFSM", "Task state: %d (0=Running, 1=Ready, 2=Blocked, 3=Suspended, 4=Deleted)", finalState);
            // Leave handle as-is for debugging
            return;
        }


        _fsmTaskHandle = nullptr;
    }

    LOG_INFO("RocketFSM", "Stopped");
}

bool RocketFSM::sendEvent(FSMEvent event, RocketState targetState, void *eventData)
{
    if (event == FSMEvent::START_READY_FOR_LAUNCH) {
        if (_readyAttemptStatus.exchange(ReadyAttemptStatus::PENDING) == ReadyAttemptStatus::PENDING)
            return false; // Only one preparation may be queued at a time.
    }
    if (!_eventQueue)
    {
        LOG_ERROR("RocketFSM", "ERROR: Event queue not initialized");
        if (event == FSMEvent::START_READY_FOR_LAUNCH)
            _readyAttemptStatus.store(ReadyAttemptStatus::QUEUE_FAILED);
        return false;
    }

    FSMEventData eventMsg(event, targetState, eventData);

    BaseType_t result = xQueueSend(_eventQueue, &eventMsg, 0);
    if (result == pdPASS)
    {
        LOG_INFO("RocketFSM", "Event %d sent successfully", static_cast<int>(event));
        return true;
    }
    else
    {
        LOG_ERROR("RocketFSM", "ERROR: Failed to send event %d (queue full?)", static_cast<int>(event));
        if (event == FSMEvent::START_READY_FOR_LAUNCH)
            _readyAttemptStatus.store(ReadyAttemptStatus::QUEUE_FAILED);
        return false;
    }
}

const char *RocketFSM::getReadyAttemptStatus() const
{
    switch (_readyAttemptStatus.load()) {
    case ReadyAttemptStatus::IDLE: return "idle";
    case ReadyAttemptStatus::PENDING: return "pending";
    case ReadyAttemptStatus::SCHEDULED: return "scheduled";
    case ReadyAttemptStatus::READY: return "ready";
    case ReadyAttemptStatus::QUEUE_FAILED: return "queue_failed";
    case ReadyAttemptStatus::INVALID_STATE: return "invalid_state";
    case ReadyAttemptStatus::FILE_BUSY: return "file_busy";
    case ReadyAttemptStatus::FILENAME_FAILED: return "filename_failed";
    case ReadyAttemptStatus::CONFIG_LOCK_FAILED: return "config_lock_failed";
    case ReadyAttemptStatus::FILE_PREP_FAILED: return "file_prep_failed";
    case ReadyAttemptStatus::FILE_ACTIVATION_FAILED: return "file_activation_failed";
    case ReadyAttemptStatus::TRANSITION_FAILED: return "transition_failed";
    case ReadyAttemptStatus::CONFIG_UNLOCK_FAILED: return "config_unlock_failed";
    }
    return "unknown";
}

RocketState RocketFSM::getCurrentState()
{
    if (_stateMutex && xSemaphoreTake(_stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        RocketState state = _currentState;
        xSemaphoreGive(_stateMutex);
        return state;
    }
    return _currentState; // Fallback without mutex
}

FlightPhase RocketFSM::getCurrentPhase()
{
    RocketState state = getCurrentState();

    switch (state)
    {
    case RocketState::INACTIVE:
    case RocketState::GROUND_SERVICES:
    case RocketState::CALIBRATING:
    case RocketState::READY_FOR_LAUNCH:
        return FlightPhase::PRE_FLIGHT;

    case RocketState::LAUNCH:
    case RocketState::ACCELERATED_FLIGHT:
    case RocketState::BALLISTIC_FLIGHT:
    case RocketState::APOGEE:
        return FlightPhase::FLIGHT;

    case RocketState::STABILIZATION:
    case RocketState::DECELERATION:
    case RocketState::LANDING:
    case RocketState::RECOVERED:
    case RocketState::EMERGENCY_RECOVERY:
        return FlightPhase::RECOVERY;

    default:
        return FlightPhase::PRE_FLIGHT;
    }
}

void RocketFSM::forceTransition(RocketState newState)
{
    LOG_INFO("RocketFSM", "Force transition to %s", getStateString(newState));
    sendEvent(FSMEvent::FORCE_TRANSITION, newState);
}

bool RocketFSM::isFinished()
{
    return getCurrentState() == RocketState::RECOVERED;
}

void RocketFSM::deployMain()
{
    if (_mainDeploymentCommanded)
    {
        LOG_INFO("RocketFSM", "MAIN already commanded, skipping");
        return;
    }

    LOG_INFO("RocketFSM", "Deploying MAIN");
    if (_logger) {
        _logger->logInfo("RocketFSM", "Main deployment commanded");
    }

    const RuntimeConfig config = runtime_config_get_flight_snapshot();
    fireActuator(_board->get_main_actuator_pin(), config.actuators);
    _mainDeploymentCommanded = true;

    _rocketModel->setOpenMainCommand();
    
}


void RocketFSM::deployDrogue()
{
    if (_drogueDeploymentCommanded)
    {
        LOG_INFO("RocketFSM", "DROGUE already commanded, skipping");
        return;
    }

    
    LOG_INFO("RocketFSM", "Deploying DROGUE");
    if (_logger) {
        _logger->logInfo("RocketFSM", "Drogue deployment commanded");
    }
    
    const RuntimeConfig config = runtime_config_get_flight_snapshot();
    fireActuator(_board->get_drogue_actuator_pin(), config.actuators);
    _drogueDeploymentCommanded = true;
    
    _rocketModel->setOpenDrogueCommand();
}


void RocketFSM::deployApogeeRecovery()
{
    const auto recoveryMode = static_cast<RecoveryMode>(runtime_config_get_flight_snapshot().recovery.mode);
    if (recoveryMode == RecoveryMode::OneParachuteMode)
    {
        LOG_INFO("RocketFSM", "APOGEE recovery policy: OneParachuteMode -> deploy MAIN (and DROGUE)");
        deployMain();
        deployDrogue(); // the parachute is attached to both main-pin and drogue-pin. so for safety command both.
    }
    else if (recoveryMode == RecoveryMode::TwoParachuteMode)
    {
        LOG_INFO("RocketFSM", "APOGEE recovery policy: TwoParachuteMode -> deploy DROGUE");
        deployDrogue();
    }
}


void RocketFSM::deployStabilizationExitRecovery()
{
    const auto recoveryMode = static_cast<RecoveryMode>(runtime_config_get_flight_snapshot().recovery.mode);
    if (recoveryMode == RecoveryMode::OneParachuteMode)
    {
        LOG_INFO("RocketFSM", "STABILIZATION exit recovery policy: OneParachuteMode -> no deployment");
        return;
    }
    else if (recoveryMode == RecoveryMode::TwoParachuteMode)
    {
        LOG_INFO("RocketFSM", "STABILIZATION exit recovery policy: TwoParachuteMode -> deploy MAIN");
        deployMain();
    }
}

/**
 * Only the barometer is used, and only for how it is changing: after a
 * restart there is no reference left to say how high the vehicle is. Descending
 * wins over every other reading.
 */
void RocketFSM::runEmergencyRecovery(uint32_t now)
{
    PressureSensorData baro;
    if (_rocketModel->getMS561101BA03Data_1(baro) == SensorReadStatus::OK &&
        baro.timestamp != _emergencyLastBaroTimestamp)
    {
        _emergencyLastBaroTimestamp = baro.timestamp;
        _descentDetector.addSample(baro.pressure, baro.timestamp);
    }

    // The transition is queued rather than immediate, so check with this variable.
    if (_emergencyDeployCommanded) return;

    LOG_EVERY_MS(500, INFO, "RocketFSM", "EMERGENCY_RECOVERY: %.2f m/s, level for %lu ms%s",
                 _descentDetector.rateMps(),
                 static_cast<unsigned long>(_descentDetector.levelForMs(now)),
                 _descentDetector.isStuck() ? ", BAROMETER NOT CHANGING" : "");

    if (_descentDetector.verdict() == DescentDetector::Verdict::Descending)
    {
        const uint8_t attempts = FlightFlags::deployAttempts();
        if (attempts >= EMERGENCY_MAX_DEPLOY_ATTEMPTS)
        {
            // In boot loop for some reason, maybe deploying causes a brownout.
            // Stop after MAX ATTEMPTS.
            LOG_EVERY_MS(2000, ERROR, "RocketFSM",
                         "EMERGENCY_RECOVERY: descending, but %u deploy attempts already made.",
                         attempts);
            return;
        }

        LOG_WARNING("RocketFSM", "EMERGENCY_RECOVERY: descending at %.2f m/s, deploying recovery now",
                    _descentDetector.rateMps());

        // Pyro first, flash second
        deployApogeeRecovery();
        FlightFlags::recordDeployAttempt();

        _emergencyDeployCommanded = true;
        sendEvent(FSMEvent::EMERGENCY_DEPLOYED);
        return;
    }

    if (_descentDetector.levelForMs(now) >= EMERGENCY_STAND_DOWN_MS)
    {
        if (_descentDetector.isStuck())
        {
            // Standing still and reading nothing look identical from here, but a
            // live sensor holding position still jitters in its last bits. One
            // that does not is reporting no world at all.
            LOG_ERROR("RocketFSM", "EMERGENCY_RECOVERY: the barometer never changed by a single count. "
                                   "Standing down, but treat this reading as unverified");
        }
        LOG_WARNING("RocketFSM", "EMERGENCY_RECOVERY: nothing moving for %d ms, standing down to ground services",
                    EMERGENCY_STAND_DOWN_MS);
        sendEvent(FSMEvent::EMERGENCY_STAND_DOWN);
    }
}

void RocketFSM::setupStateActions()
{
    LOG_INFO("RocketFSM", "Setting up state actions...");

    // INACTIVE state
    _stateActions[RocketState::INACTIVE] = std::make_unique<StateAction>(RocketState::INACTIVE);
    _stateActions[RocketState::INACTIVE]->setEntryAction([this]()
                                                        { LOG_INFO("RocketFSM", "Entering INACTIVE"); });
    // CALIBRATING state
    _stateActions[RocketState::CALIBRATING] = std::make_unique<StateAction>(RocketState::CALIBRATING);
    _stateActions[RocketState::CALIBRATING]
        ->setEntryAction([this]()
                         {
                             LOG_INFO("RocketFSM", "Entering CALIBRATING");
                             const RuntimeConfig cfg = runtime_config_get_flight_snapshot();
                             _rocketModel->setCalibrationSampleTargets(cfg.calibration.barometer_samples,
                                                                      cfg.calibration.temperature_samples);
                         })
        .setExitAction([this]()
                       { LOG_INFO("RocketFSM", "Exiting CALIBRATING"); })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Calib", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Calib1", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Calib", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Calib", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true))
        .addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Calib", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_0, true)))
        //.addTask(TaskConfig(TaskType::STORAGE, "Storage_Calib", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        ;
    // GROUND_SERVICES state
    _stateActions[RocketState::GROUND_SERVICES] = std::make_unique<StateAction>(RocketState::GROUND_SERVICES);
    _stateActions[RocketState::GROUND_SERVICES]
        ->setEntryAction([this]() {
            LOG_INFO("RocketFSM", "Entering GROUND_SERVICES");
        })
        .setExitAction([this]() {
            LOG_INFO("RocketFSM", "Exiting GROUND_SERVICES");
        })
        /*
         * Ground Services runs alongside the acquisition tasks so the dashboard
         * can show live sensor/GPS data and the operator can verify the downlink
         * before arming. Keep the task set here as small as possible: the HTTP
         * server needs contiguous internal RAM per open socket on the
         * ESP32-S3-WROOM-1-N16.
         */
        .addTask(TaskConfig(TaskType::GROUND_SERVICES, "GroundServices", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true))
        // The recorder task is ready here, but opens no flight file until arming.
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Ground", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Ground", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Ground", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Ground", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Ground", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true))
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Ground", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        ;
    // READY_FOR_LAUNCH state
    _stateActions[RocketState::READY_FOR_LAUNCH] = std::make_unique<StateAction>(RocketState::READY_FOR_LAUNCH);
    _stateActions[RocketState::READY_FOR_LAUNCH]
        ->setEntryAction([this]()
                         {
                             // Reset at entry. This indicates for how long we have high
                             // enough accelerationt to transition to LAUNCH.
                             _launchHighSince = 0;
                             LOG_INFO("RocketFSM", "Entering READY_FOR_LAUNCH");
                             // Record that a flight is starting
                             FlightFlags::setLaunched(true);
                         })
        #if AURORA_HIL_ENABLED
        // TODO: do not treat HilSimulationTask as a normal fsm task, start in ONCE from rocketfsm.
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Ready", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)) // Might need way more memory
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Ready", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Ready", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        // The same task persists through READY and flight; READY alone uses
        // bounded periodic sensor batches so a long hold cannot fill flash.
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Ready", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        //.addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Ready", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)))
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Ready", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask((TaskConfig(TaskType::TELEMETRY, "Telemetry_Ready", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true)))
        ;

    // LAUNCH state
    _stateActions[RocketState::LAUNCH] = std::make_unique<StateAction>(RocketState::LAUNCH);
    _stateActions[RocketState::LAUNCH]
        ->setEntryAction([this]()
                         { LOG_INFO("RocketFSM", "Entering LAUNCH"); })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Launch", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)) // Might need way more memory
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Launch", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Launch", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Launch", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        //.addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Launch", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)))
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Launch", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Launch", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));
    _stateActions[RocketState::ACCELERATED_FLIGHT] = std::make_unique<StateAction>(RocketState::ACCELERATED_FLIGHT);
    _stateActions[RocketState::ACCELERATED_FLIGHT]
        ->setEntryAction([this]()
                         {
                             _acceleratedPeakVelocityMps = 0.0f;
                             _acceleratedLastVelocityTimestamp = 0;
                             _burnoutConfirmationSamples = 0;
                             LOG_INFO("RocketFSM", "Entering ACCELERATED_FLIGHT");
                         })
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Accel", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Accel", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)) // Might need way more memory
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Accel", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Accel", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Accel", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        //.addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Accel", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Accel", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));

    _stateActions[RocketState::BALLISTIC_FLIGHT] = std::make_unique<StateAction>(RocketState::BALLISTIC_FLIGHT);
    _stateActions[RocketState::BALLISTIC_FLIGHT]
        ->setEntryAction([this]()
                         { LOG_INFO("RocketFSM", "Entering BALLISTIC_FLIGHT"); })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Ballistic", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Ballistic", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Ballistic", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Ballistic", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        // Airbrakes run in ballistic flight only; the task itself stays idle below the opening altitude.
        .addTask(TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Ballistic", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Ballistic", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Ballistic", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));

    _stateActions[RocketState::APOGEE] = std::make_unique<StateAction>(RocketState::APOGEE);
    _stateActions[RocketState::APOGEE]
        ->setEntryAction([this]()
                        {
                            LOG_INFO("RocketFSM", "Entering APOGEE");
                            deployApogeeRecovery();
                            // tone(BUZZER_PIN, 1000, 500);             // Sound buzzer at 1kHz for 500ms
                        })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Apogee", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Apogee", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Apogee", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Apogee", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Apogee", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        // Kept AIRBRAKES on APOGEE too as the transition stop could have hold the recovery deployment by up to 1.7 s (in HIL)
        .addTask(TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Apogee", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Apogee", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));

    _stateActions[RocketState::STABILIZATION] = std::make_unique<StateAction>(RocketState::STABILIZATION);
    _stateActions[RocketState::STABILIZATION]
        ->setExitAction([this]()
                        {
                            LOG_INFO("RocketFSM", "Exiting STABILIZATION");
                            deployStabilizationExitRecovery();
                            // tone(BUZZER_PIN, 1000, 500);           // Sound buzzer at 1kHz for 500ms
                        })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Stabilization", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Stabilization", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Stabilization", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Stabilization", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Stabilization", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        // .addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Stabilization", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Stabilization", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));

    _stateActions[RocketState::DECELERATION] = std::make_unique<StateAction>(RocketState::DECELERATION);
    _stateActions[RocketState::DECELERATION]
        ->setEntryAction([this]()
                         { LOG_INFO("RocketFSM", "Entering DECELERATION"); })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Deceleration", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Deceleration", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Deceleration", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Deceleration", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Deceleration_8", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        // .addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Deceleration", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Deceleration", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));
    _stateActions[RocketState::LANDING] = std::make_unique<StateAction>(RocketState::LANDING);
    _stateActions[RocketState::LANDING]
        ->setEntryAction([this]()
                         {
                             resetLandingWindow();
                             _landingLastVelocityTimestamp = 0;
                             LOG_INFO("RocketFSM", "Entering LANDING");
                         })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Landing", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Landing", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Landing", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        .addTask(TaskConfig(TaskType::ALTITUDE, "Altitude_Landing", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::STORAGE, "Storage_Landing", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        // .addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Landing", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Landing", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));
    _stateActions[RocketState::RECOVERED] = std::make_unique<StateAction>(RocketState::RECOVERED);
    _stateActions[RocketState::RECOVERED]
        ->setEntryAction([this]()
                         {
                             // Flight has ended.
                             FlightFlags::setLaunched(false);
#if AURORA_HIL_ENABLED
                             LOG_INFO("RocketFSM", "Entering RECOVERED; rebooting after the final HIL response");
#else
                             LOG_INFO("RocketFSM", "Entering RECOVERED; rebooting into pre-flight services");
                             esp_restart();
#endif
                         })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Recovered", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Recovered", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        .addTask(TaskConfig(TaskType::GPS, "Gps_Recovered", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_1, true))
        #endif
        // .addTask(TaskConfig(TaskType::STORAGE, "Storage_Recovered", 8192, TaskPriority::TASK_CRITICAL, TaskCore::CORE_1, true))
        // .addTask((TaskConfig(TaskType::AIRBRAKES, "Airbrakes_Recovered", 4096, TaskPriority::TASK_HIGH, TaskCore::CORE_0, true)))
        .addTask(TaskConfig(TaskType::TELEMETRY, "Telemetry_Recovered", 4096, TaskPriority::TASK_MEDIUM, TaskCore::CORE_1, true));

    // EMERGENCY_RECOVERY: Only sensor task for barometer.
    _stateActions[RocketState::EMERGENCY_RECOVERY] = std::make_unique<StateAction>(RocketState::EMERGENCY_RECOVERY);
    _stateActions[RocketState::EMERGENCY_RECOVERY]
        ->setEntryAction([this]()
                         {
                             LOG_WARNING("RocketFSM", "Entering EMERGENCY_RECOVERY: booted with a flight in progress");
                             _descentDetector.configure(EMERGENCY_DESCENT_THRESHOLD_MPS, EMERGENCY_WINDOW_MS);
                             _emergencyLastBaroTimestamp = 0;
                             _emergencyDeployCommanded = false;
                         })
        #if AURORA_HIL_ENABLED
        .addTask(TaskConfig(TaskType::HIL_SIMULATION, "HIL_Emergency", (4096+1024), TaskPriority::TASK_HIGH, TaskCore::CORE_0, true))
        #else
        .addTask(TaskConfig(TaskType::SENSOR, "Sensor_Emergency", 4096, TaskPriority::TASK_CRITICAL, TaskCore::CORE_0, true))
        #endif
        ;

    LOG_INFO("RocketFSM", "State actions setup complete");
}

void RocketFSM::setupTransitions()
{
    LOG_INFO("RocketFSM", "Setting up transitions...");

    // Basic event-driven transitions
    _transitionManager->addTransition(Transition(
        RocketState::INACTIVE,
        RocketState::CALIBRATING,
        FSMEvent::START_CALIBRATION));

    _transitionManager->addTransition(Transition(
        RocketState::CALIBRATING,
        RocketState::GROUND_SERVICES,
        FSMEvent::CALIBRATION_COMPLETE));

    _transitionManager->addTransition(Transition(
        RocketState::GROUND_SERVICES,
        RocketState::READY_FOR_LAUNCH,
        FSMEvent::START_READY_FOR_LAUNCH));

    _transitionManager->addTransition(Transition(
        RocketState::READY_FOR_LAUNCH,
        RocketState::LAUNCH,
        FSMEvent::LAUNCH_DETECTED));

    _transitionManager->addTransition(Transition(
        RocketState::LAUNCH,
        RocketState::ACCELERATED_FLIGHT,
        FSMEvent::LIFTOFF_STARTED));

    _transitionManager->addTransition(Transition(
        RocketState::ACCELERATED_FLIGHT,
        RocketState::BALLISTIC_FLIGHT,
        FSMEvent::ACCELERATION_COMPLETE));

    _transitionManager->addTransition(Transition(
        RocketState::BALLISTIC_FLIGHT,
        RocketState::APOGEE,
        FSMEvent::APOGEE_REACHED));

    _transitionManager->addTransition(Transition(
        RocketState::APOGEE,
        RocketState::STABILIZATION,
        FSMEvent::DROGUE_READY));

    _transitionManager->addTransition(Transition(
        RocketState::STABILIZATION,
        RocketState::DECELERATION,
        FSMEvent::STABILIZATION_COMPLETE));

    _transitionManager->addTransition(Transition(
        RocketState::DECELERATION,
        RocketState::LANDING,
        FSMEvent::DECELERATION_COMPLETE));

    _transitionManager->addTransition(Transition(
        RocketState::LANDING,
        RocketState::RECOVERED,
        FSMEvent::LANDING_COMPLETE));

    _transitionManager->addTransition(Transition(
        RocketState::INACTIVE,
        RocketState::EMERGENCY_RECOVERY,
        FSMEvent::EMERGENCY_RECOVERY_START));
    _transitionManager->addTransition(Transition(
        RocketState::EMERGENCY_RECOVERY,
        RocketState::STABILIZATION,
        FSMEvent::EMERGENCY_DEPLOYED));
    _transitionManager->addTransition(Transition(
        RocketState::EMERGENCY_RECOVERY,
        RocketState::GROUND_SERVICES,
        FSMEvent::EMERGENCY_STAND_DOWN));

    // Emergency abort transition from any state to INACTIVE
    for (int state = static_cast<int>(RocketState::INACTIVE); state <= static_cast<int>(RocketState::EMERGENCY_RECOVERY); ++state)
    {
        _transitionManager->addTransition(Transition(
            static_cast<RocketState>(state),
            RocketState::INACTIVE,
            FSMEvent::EMERGENCY_ABORT));
    }

    // Add more transitions as needed...

    LOG_INFO("RocketFSM", "Transitions setup complete");
}

bool RocketFSM::transitionTo(RocketState newState)
{
    if (_isTransitioning)
    {
        LOG_WARNING("RocketFSM", "Already transitioning, ignoring");
        return false;
    }

    if (newState == _currentState)
    {
        return false;
    }

    _isTransitioning = true;

    if (xSemaphoreTake(_stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        // File preparation may have succeeded, but do not mark it active/LATEST
        // until the transition mutex is held and READY can actually be entered.
        if (_currentState == RocketState::GROUND_SERVICES &&
            newState == RocketState::READY_FOR_LAUNCH &&
            (!_taskManager || !_taskManager->activateFlightLog())) {
            LOG_ERROR("RocketFSM", "[TRANSITION] Cannot activate prepared flight log");
            _readyAttemptStatus.store(ReadyAttemptStatus::FILE_ACTIVATION_FAILED);
            xSemaphoreGive(_stateMutex);
            _isTransitioning = false;
            return false;
        }
        LOG_INFO("RocketFSM", "[TRANSITION] %s -> %s",
                 getStateString(_currentState),
                 getStateString(newState));
        if (_logger) {
            char message[64];
            snprintf(message, sizeof(message), "%.24s -> %.24s",
                     getStateString(_currentState), getStateString(newState));
            _logger->logInfo("RocketFSM", message);
        }

        // Execute exit action for current state
        if (_stateActions[_currentState])
        {
            _stateActions[_currentState]->onExit();
        }

        
        // Fetch configurations for current (old) state and target (new) state
        std::vector<TaskConfig> oldTaskConfigs;
        if (_stateActions[_currentState])
        {
            oldTaskConfigs = _stateActions[_currentState]->getTaskConfigs();
        }

        std::vector<TaskConfig> newTaskConfigs;
        if (_stateActions[newState])
        {
            newTaskConfigs = _stateActions[newState]->getTaskConfigs();
        }

        if (_taskManager)
        {
            if (newState == RocketState::RECOVERED) {
                _taskManager->markFlightLogComplete();
            }
            // Stop tasks that are no longer needed in the new state
            for (const auto& oldTask : oldTaskConfigs)
            {
                auto it = std::find_if(newTaskConfigs.begin(), newTaskConfigs.end(),
                                       [&](const TaskConfig& c) { return c.type == oldTask.type; });

                if (it == newTaskConfigs.end())
                {
                    try {
                        LOG_INFO("RocketFSM", "[TRANSITION] Task Diff: Stopping no longer needed task type %d", static_cast<int>(oldTask.type));
                        _taskManager->stopTask(oldTask.type);
                    } catch (const std::exception &e) {
                        LOG_ERROR("RocketFSM", "[TRANSITION] ERROR: Exception stopping task: %s", e.what());
                    }
                }
            }
        }

        // Update internal FSM state tracking
        _previousState = _currentState;
        _currentState = newState;
        _stateStartTime = Utils::millis();
        // Every log line from here on carries the new state.
        SerialLogger::setStateTag(getStateString(_currentState));

        // Execute entry action for new state
        if (_stateActions[_currentState])
        {
            _stateActions[_currentState]->onEntry();
        }

        // Start tasks that are newly required in the new state
        if (_taskManager)
        {
            for (const auto& newTask : newTaskConfigs)
            {
                auto it = std::find_if(oldTaskConfigs.begin(), oldTaskConfigs.end(),
                                       [&](const TaskConfig& c) { return c.type == newTask.type; });

                if (it == oldTaskConfigs.end())
                {
                    try {
                        LOG_INFO("RocketFSM", "[TRANSITION] Task Diff: Starting newly required task type %d", static_cast<int>(newTask.type));
                        _taskManager->startTask(newTask.type, newTask);
                    } catch (const std::exception &e) {
                        LOG_ERROR("RocketFSM", "[TRANSITION] ERROR: Exception starting task: %s", e.what());
                    }
                }
            }
        }

        xSemaphoreGive(_stateMutex);

        LOG_INFO("RocketFSM", "[TRANSITION] Complete - Free heap: %u bytes", esp_get_free_heap_size());
        _isTransitioning = false;
        return true;
    }
    else
    {
        LOG_ERROR("RocketFSM", "[TRANSITION] ERROR: Failed to acquire state mutex");
    }
    
    _isTransitioning = false;
    return false;
}

void RocketFSM::processEvent(const FSMEventData &eventData)
{
    LOG_INFO("RocketFSM", "Processing event %d in state %s",
             static_cast<int>(eventData.event),
             getStateString(_currentState));

    if (eventData.event == FSMEvent::FORCE_TRANSITION)
    {
        LOG_INFO("RocketFSM", "Force transition to %s",
                 getStateString(eventData.targetState));
        transitionTo(eventData.targetState);
        return;
    }

    // Find valid transition
    auto newState = _transitionManager->findTransition(_currentState, eventData.event);
    if (!newState.has_value())
    {
        LOG_WARNING("RocketFSM", "No valid transition for event %d in state %s",
                    static_cast<int>(eventData.event),
                    getStateString(_currentState));
        if (eventData.event == FSMEvent::START_READY_FOR_LAUNCH)
            _readyAttemptStatus.store(ReadyAttemptStatus::INVALID_STATE);
        return;
    }

    const bool preparingReady = _currentState == RocketState::GROUND_SERVICES &&
                                eventData.event == FSMEvent::START_READY_FOR_LAUNCH;
    if (preparingReady)
    {
        char reason[128] = {};
        if (!StorageLoggingTask::tryBeginFileOperation()) {
            LOG_ERROR("RocketFSM", "Refusing READY_FOR_LAUNCH: file operation in progress");
            _readyAttemptStatus.store(ReadyAttemptStatus::FILE_BUSY);
            return;
        }
        if (!_taskManager || !_taskManager->prepareStorageLogging())
        {
            LOG_ERROR("RocketFSM", "Refusing READY_FOR_LAUNCH: flight recorder filename is not prepared");
            _readyAttemptStatus.store(ReadyAttemptStatus::FILENAME_FAILED);
            StorageLoggingTask::endFileOperation();
            return;
        }
        if (runtime_config_lock_for_flight(reason, sizeof(reason)) != ESP_OK)
        {
            LOG_ERROR("RocketFSM", "Refusing READY_FOR_LAUNCH: config lock failed: %s", reason);
            _readyAttemptStatus.store(ReadyAttemptStatus::CONFIG_LOCK_FAILED);
            StorageLoggingTask::endFileOperation();
            return;
        }
        if (!_taskManager->prepareFlightLog()) {
            const esp_err_t unlockError = runtime_config_unlock_after_recovery();
            LOG_ERROR("RocketFSM", "Refusing READY_FOR_LAUNCH: flight log preparation failed%s",
                      unlockError == ESP_OK ? "" : "; configuration remains locked");
            _readyAttemptStatus.store(unlockError == ESP_OK
                ? ReadyAttemptStatus::FILE_PREP_FAILED : ReadyAttemptStatus::CONFIG_UNLOCK_FAILED);
            StorageLoggingTask::endFileOperation();
            return;
        }
    }

    if (preparingReady)
    {
        // Everything that can refuse the arming has already succeeded, and both
        // remaining failure paths inside transitionTo() return before any task
        // is stopped, so a refusal leaves Ground Services and its AP running.
        // Publish here: the transition takes the Wi-Fi down with it, so this is
        // the last state the dashboard can read.
        _readyAttemptStatus.store(ReadyAttemptStatus::SCHEDULED);
        LOG_INFO("RocketFSM", "READY_FOR_LAUNCH scheduled: committing transition, Ground Services will stop");
    }

    const bool transitioned = transitionTo(newState.value());
    if (preparingReady) {
        if (!transitioned) {
            const esp_err_t unlockError = runtime_config_unlock_after_recovery();
            LOG_ERROR("RocketFSM", "READY_FOR_LAUNCH transition failed%s",
                      unlockError == ESP_OK ? "" : "; configuration remains locked");
            if (unlockError != ESP_OK)
                _readyAttemptStatus.store(ReadyAttemptStatus::CONFIG_UNLOCK_FAILED);
            else if (_readyAttemptStatus.load() == ReadyAttemptStatus::SCHEDULED)
                _readyAttemptStatus.store(ReadyAttemptStatus::TRANSITION_FAILED);
        } else {
            _readyAttemptStatus.store(ReadyAttemptStatus::READY);
        }
        StorageLoggingTask::endFileOperation();
    }
}

void RocketFSM::checkTransitions()
{
    // Check for automatic transitions quickly (fast paths first)
    if (_transitionManager->checkAutomaticTransitions(_currentState, _stateStartTime))
    {
        return; // automatic transition handled
    }

    // Get accelerometer data before switch statement
    auto accX = 0.0f;
    auto accY = 0.0f;
    auto accZ = 0.0f;
    IMUData outBno055Data;
    SensorReadStatus imuStatus = _rocketModel->getBNO055Data(outBno055Data);
    
    if(imuStatus == SensorReadStatus::OK) {
        accX = outBno055Data.acceleration_x;
        accY = outBno055Data.acceleration_y;
        accZ = outBno055Data.acceleration_z;
    }

    const RuntimeConfig runtimeCfg = runtime_config_get_flight_snapshot();
    const auto accMag = sqrt(accX * accX + accY * accY + accZ * accZ);
    LOG_EVERY_MS(ACCELERATION_LOG_PERIOD_MS, INFO, "RocketFSM", "ax: %.5f ay: %.5f az: %.5f mag: %.5f", accX, accY, accZ, accMag);

    // Fast state-based checks
    switch (_currentState)
    {
    case RocketState::INACTIVE:
        if (FlightFlags::isLaunched())
        {
            LOG_WARNING("RocketFSM", "Launched flag raised: last reboot was mid flight!");
            sendEvent(FSMEvent::EMERGENCY_RECOVERY_START);
        }
        else
        {
            sendEvent(FSMEvent::START_CALIBRATION);
        }
        break;

    case RocketState::EMERGENCY_RECOVERY:
        runEmergencyRecovery(Utils::millis());
        break;

    case RocketState::GROUND_SERVICES:
        // Wait for an explicit authenticated dashboard or operator event.
        break;

    case RocketState::CALIBRATING:
    {
        PressureSensorData outBaroData;
        const SensorReadStatus baroStatus = runtimeCfg.altitude.selected_barometer == 1
            ? _rocketModel->getMS561101BA03Data_1(outBaroData)
            : _rocketModel->getMS561101BA03Data_2(outBaroData);
        bool useBaroSample = baroStatus == SensorReadStatus::OK;

#if AURORA_HIL_ENABLED
        static bool hasLastBaroTimestamp = false;
        static uint32_t lastBaroTimestamp = 0;

        if (useBaroSample)
        {
            useBaroSample = !hasLastBaroTimestamp || (outBaroData.timestamp != lastBaroTimestamp);

            if (useBaroSample)
            {
                hasLastBaroTimestamp = true;
                lastBaroTimestamp = outBaroData.timestamp;
            }
        }
#endif

        if (useBaroSample)
        {
            if (outBaroData.pressure > 0.0f)
            {
                _rocketModel->addBarometerSample(outBaroData.pressure);
            }

            const bool wasTemperatureZeroed = _rocketModel->isTemperatureZeroed();
            _rocketModel->addTemperatureSample(outBaroData.temperature + 273.15f);
            if (!wasTemperatureZeroed && _rocketModel->isTemperatureZeroed())
            {
                const float temperatureC = _rocketModel->getLaunchpadBaseTemperature() - 273.15f;
                const esp_err_t err = runtime_config_set_launch_site_temperature(temperatureC);
                if (err == ESP_OK)
                    LOG_INFO("RocketFSM", "Launch site temperature set to %.2f C from the barometer", temperatureC);
                else
                    LOG_WARNING("RocketFSM", "Launch site temperature not updated: %s", esp_err_to_name(err));
            }
        }

        const bool isBaroReady = _rocketModel->isBarometerZeroed();
        // In a non-fusion mode (AMG) the BNO055 never updates CALIB_STAT, so
        // there is no IMU calibration to wait for.
        const bool isImuFusion = _rocketModel->isIMUFusionMode();
        const bool isBnoReady  = _rocketModel->isSensorSystemCalibrated();

        if (useBaroSample)
        {
            LOG_EVERY_MS(1000, INFO, "RocketFSM", "CALIBRATING: Baro Ready=%d (samples=%u), IMU Ready=%d (%s)",
                         isBaroReady, _rocketModel->getBarometerSampleCount(), isBnoReady,
                         isImuFusion ? "fusion" : "non-fusion: skipped");
        }

        if (isBaroReady && isBnoReady)
        {
            LOG_INFO("RocketFSM", "Calibration complete! Baro zeroed, IMU %s.",
                     isImuFusion ? "calibrated" : "skipped");
            sendEvent(FSMEvent::CALIBRATION_COMPLETE);
        }
        else if (Utils::millis() - _stateStartTime > runtimeCfg.calibration.timeout_ms)
        {
            LOG_WARNING("RocketFSM", "Calibration timeout! Forcing completion. Baro Ready: %d, IMU Ready: %d",
                        isBaroReady, isBnoReady);
            sendEvent(FSMEvent::CALIBRATION_COMPLETE);
        }

        break;
    }
    case RocketState::READY_FOR_LAUNCH:
        try {
            auto accMag = sqrt(accX * accX + accY * accY + accZ * accZ);
            const bool accelAboveThreshold = accMag > runtimeCfg.flight.liftoff_accel_threshold_mps2;

            if (accelAboveThreshold)
            {
                if (_launchHighSince == 0)
                {
                    _launchHighSince = Utils::millis();
                }
                else if (Utils::millis() - _launchHighSince >= runtimeCfg.flight.liftoff_timeout_ms)
                {
                    _launchDetectionTime = Utils::millis();
                    sendEvent(FSMEvent::LAUNCH_DETECTED);
                }
            }
            else 
            {
                _launchHighSince = 0;
            }
        } catch (const std::exception& e) {
            LOG_ERROR("RocketFSM", "READY_FOR_LAUNCH: Exception occurred: %s", e.what());
        }
        
        break;

    case RocketState::LAUNCH:
        // After a short delay consider liftoff started (rocket left the launch pad and is accelerating)
        LOG_EVERY_MS(200, INFO, "RocketFSM", "Now: %lu, stateStartTime: %lu, LAUNCH: elapsed=%lu ms", Utils::millis(), _stateStartTime, Utils::millis() - _stateStartTime);
        sendEvent(FSMEvent::LIFTOFF_STARTED);
        break;

    case RocketState::ACCELERATED_FLIGHT:
    {
        const uint32_t now = Utils::millis();
        const uint32_t accelElapsed = now - _launchDetectionTime;
        const uint32_t velocityTimestamp = _rocketModel->getHeightGainSpeedTimestamp();

        if (velocityTimestamp != 0 &&
            velocityTimestamp != _acceleratedLastVelocityTimestamp &&
            now - velocityTimestamp <= FLIGHT_ESTIMATE_FRESHNESS_MS)
        {
            _acceleratedLastVelocityTimestamp = velocityTimestamp;
            const float verticalVelocity = _rocketModel->getHeightGainSpeed();

            if (std::isfinite(verticalVelocity))
            {
                if (verticalVelocity > _acceleratedPeakVelocityMps)
                {
                    _acceleratedPeakVelocityMps = verticalVelocity;
                    _burnoutConfirmationSamples = 0;
                }
                else if (_acceleratedPeakVelocityMps > 0.0f &&
                         _acceleratedPeakVelocityMps - verticalVelocity >=
                             runtimeCfg.flight_transitions.burnout_velocity_drop_mps)
                {
                    if (_burnoutConfirmationSamples < BURNOUT_CONFIRMATION_SAMPLES)
                    {
                        ++_burnoutConfirmationSamples;
                    }
                }
                else
                {
                    _burnoutConfirmationSamples = 0;
                }
            }
        }

        const bool velocityDropConfirmed =
            _burnoutConfirmationSamples >= BURNOUT_CONFIRMATION_SAMPLES;
        const bool fallbackTimeout =
            accelElapsed >= runtimeCfg.flight.launch_to_ballistic_threshold_ms;

        if (velocityDropConfirmed || fallbackTimeout)
        {
            LOG_INFO("RocketFSM", "Burnout detected: peak=%.2f m/s current=%.2f m/s source=%s",
                     _acceleratedPeakVelocityMps,
                     _rocketModel->getHeightGainSpeed(),
                     velocityDropConfirmed ? "velocity" : "timeout");
            _logger->logInfo("RocketFSM", velocityDropConfirmed ? "Burnout detected: velocity"
                                                                : "Burnout detected: timeout");
            sendEvent(FSMEvent::ACCELERATION_COMPLETE);
        }
        break;
    }

    case RocketState::BALLISTIC_FLIGHT:
    {
        auto elapsed = Utils::millis() - _launchDetectionTime;
        const bool lockoutExpired = elapsed > runtimeCfg.flight.apogee_lockout_ms;
        const bool isRising       = _rocketModel->getIsRising();
        const bool maxTimeReached = elapsed >= runtimeCfg.flight.launch_to_apogee_threshold_ms;
        // Ignore all sensor apogee logic until the initial chaotic burn phase ends
        // Persisted to the flight file (Flash + SD) so every apogee trigger and
        // its cause can be recovered after the flight.
        auto logApogeeTrigger = [&](const char* reason)
        {
            char message[96];
            snprintf(message, sizeof(message), "Apogee triggered by %s at T+%lu ms h=%.2f m v=%.2f m/s",
                     reason, static_cast<unsigned long>(elapsed),
                     _rocketModel->getCurrentHeight(), _rocketModel->getHeightGainSpeed());
            if (_logger) {
                _logger->logInfo("RocketFSM", message);
            }
        };

        if (lockoutExpired)
        {
            if (!isRising || maxTimeReached)
            {
                LOG_INFO("RocketFSM", "Apogee detected! Elapsed: %lu ms", elapsed);
                logApogeeTrigger(isRising ? "max timeout" : "algorithm");
                sendEvent(FSMEvent::APOGEE_REACHED);
            }
        }
        // If we somehow haven't hit the lockout but the max time elapsed, trigger anyway
        else if (maxTimeReached)
        {
            LOG_WARNING("RocketFSM", "Apogee Lockout bypassed due to absolute max time limit!");
            logApogeeTrigger("max timeout (lockout bypassed)");
            sendEvent(FSMEvent::APOGEE_REACHED);
        }

        break;
    }

    case RocketState::APOGEE:
        LOG_EVERY_MS(500, INFO, "RocketFSM", "Drogue Opened! %d", Utils::millis()-_launchDetectionTime);
        if (Utils::millis() - _stateStartTime >= runtimeCfg.flight.drogue_apogee_timeout_ms)
        {
            sendEvent(FSMEvent::DROGUE_READY);
        }
        break;

    case RocketState::STABILIZATION:
    {
        auto currentHeight = _rocketModel->getCurrentHeight();
        
        LOG_EVERY_MS(500, INFO, "RocketFSM", "STABILIZATION: altitude=%.3f", currentHeight);
        if (currentHeight < runtimeCfg.flight.main_altitude_threshold_m)
        {
            LOG_INFO("RocketFSM", "STABILIZATION: condition met (altitude=%.3f, elapsed=%lu ms)", currentHeight, Utils::millis() - _stateStartTime);
            sendEvent(FSMEvent::STABILIZATION_COMPLETE);
        }
    
        break;
    }

    case RocketState::DECELERATION:
    {
        const float currentHeight = _rocketModel->getCurrentHeight();

        if (currentHeight < runtimeCfg.flight.touchdown_altitude_threshold_m)
        {
            sendEvent(FSMEvent::DECELERATION_COMPLETE);
        }
        
        break;
    }

    case RocketState::LANDING:
    {
        const uint32_t now = Utils::millis();
        const uint32_t velocityTimestamp = _rocketModel->getHeightGainSpeedTimestamp();
        const bool velocityFresh = velocityTimestamp != 0 &&
                                   now - velocityTimestamp <= FLIGHT_ESTIMATE_FRESHNESS_MS;
        const bool imuFresh = imuStatus == SensorReadStatus::OK &&
                              outBno055Data.timestamp != 0 &&
                              now - outBno055Data.timestamp <= FLIGHT_ESTIMATE_FRESHNESS_MS;

        // Landing is judged on the average vz (mainly for simulations with noisy data)
        if (velocityTimestamp != 0 && velocityTimestamp != _landingLastVelocityTimestamp)
        {
            _landingLastVelocityTimestamp = velocityTimestamp;
            const float verticalVelocity = _rocketModel->getHeightGainSpeed();

            if (velocityFresh && imuFresh && std::isfinite(verticalVelocity) && std::isfinite(accMag))
            {
                if (_landingWindowSamples == 0) _landingWindowStart = now;
                _landingWindowVzSum += verticalVelocity;
                _landingWindowAccSum += accMag;
                ++_landingWindowSamples;
            }
            else
            {
                resetLandingWindow();
            }
        }

        if (!velocityFresh || !imuFresh)
        {
            resetLandingWindow();
        }

        bool stabilityConfirmed = false;
        float windowMeanVz = NAN;
        float windowMeanAcc = NAN;
        if (_landingWindowSamples > 0 &&
            now - _landingWindowStart >= runtimeCfg.flight_transitions.landing_stability_ms)
        {
            windowMeanVz = _landingWindowVzSum / _landingWindowSamples;
            windowMeanAcc = _landingWindowAccSum / _landingWindowSamples;
            stabilityConfirmed =
                _landingWindowSamples >= LANDING_MIN_WINDOW_SAMPLES &&
                std::fabs(windowMeanVz) <= runtimeCfg.flight_transitions.landing_vertical_velocity_threshold &&
                std::fabs(windowMeanAcc - GRAVITY) <= runtimeCfg.flight_transitions.landing_acceleration_threshold;

            if (!stabilityConfirmed)
            {
                resetLandingWindow();
            }
        }
        const bool fallbackTimeout = now - _stateStartTime >= LANDING_RECOVERY_TIMEOUT_MS;

        if (stabilityConfirmed || fallbackTimeout)
        {
            if (stabilityConfirmed)
            {
                LOG_INFO("RocketFSM", "Landing complete: mean Vz=%.2f m/s mean accel=%.2f m/s^2 over %u samples source=stability",
                         windowMeanVz, windowMeanAcc, static_cast<unsigned>(_landingWindowSamples));
            }
            else
            {
                LOG_INFO("RocketFSM", "Landing complete: Vz=%.2f m/s accel=%.2f m/s^2 source=timeout",
                         _rocketModel->getHeightGainSpeed(), accMag);
            }
            sendEvent(FSMEvent::LANDING_COMPLETE);
        }
        break;
    }

    case RocketState::RECOVERED:
        // Nothing to do
        break;

    default:
        break;
    }
}

void RocketFSM::fsmTaskWrapper(void *parameter)
{

    RocketFSM *fsm = static_cast<RocketFSM *>(parameter);
    if (fsm)
    {
        fsm->fsmTask();
    }

    vTaskDelete(NULL);
}

void RocketFSM::fsmTask()
{
    LOG_INFO("RocketFSM", "Main task started");

    FSMEventData eventData(FSMEvent::NONE);
    TickType_t xLastWakeTime = xTaskGetTickCount();
    unsigned long loopCounter = 0;
    esp_task_wdt_add(NULL);

    while (_isRunning)
    {
        esp_task_wdt_reset();

        if (_isTransitioning)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        // Check for automatic transitions
        checkTransitions();

        // Process events from queue
        if (_eventQueue && xQueueReceive(_eventQueue, &eventData, pdMS_TO_TICKS(20)) == pdPASS)
        {
            if (!_isTransitioning)
            {
                processEvent(eventData);
            }
        }

        loopCounter++;
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20)); // 50Hz
    }
    esp_task_wdt_delete(NULL);

    LOG_INFO("RocketFSM", "Main task ended");
}

const char* RocketFSM::getStateString(RocketState state) const
{
    return rocketStateToString(state);
}

size_t RocketFSM::getActiveTaskStackHealth(TaskStackHealth *out, size_t capacity) const
{
    return _taskManager ? _taskManager->getActiveTaskStackHealth(out, capacity) : 0;
}

void RocketFSM::logActiveTaskStackHealth() const
{
    if (_taskManager) _taskManager->logActiveTaskStackHealth();
}
