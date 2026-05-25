from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor, ForceSensor
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch



# Hub2 receive messages from Hub1 on channel 1
hub = PrimeHub(observe_channels=[1])

# Conveyor motor and color sensor
motor_b = Motor(Port.D)
C1 = ColorSensor(Port.B)

# Robot arm motors
SPIN_MOTOR = Motor(Port.E)   # Horizontal: plus = clockwise
ARM_MOTOR = Motor(Port.C)    # Vertical: neagative = up
GRAP_MOTOR = Motor(Port.A)   # Gripper: minus = release


# =====================================================
# Adjustable settings
# =====================================================

# Conveyor normal running speed
NORMAL_SPEED = -100

# After receiving Hub1 signal, conveyor runs first before color detection starts
START_IGNORE_TIME = 1000     # ms

# After color is detected, conveyor keeps running for this time
RUN_AFTER_DETECTION_TIME = 1050   # ms

# Wait before robot arm starts after conveyor stops
WAIT_BEFORE_ARM = 1000       # ms

# Extra waiting time after robot arm has finished
EXTRA_WAIT_TIME = 500        # ms

# Target colors
TARGET_COLORS = [Color.RED, Color.YELLOW, Color.BLUE]

# Color-specific release positions
RED_RELEASE_POSITION = -100
YELLOW_RELEASE_POSITION = -130
BLUE_RELEASE_POSITION = -60


# =====================================================
# System setup
# =====================================================

# Timer for event log timestamps
watch = StopWatch()

# Motor control limits
motor_b.control.limits(speed=1000, acceleration=10000)

# At the beginning, conveyor does not move
motor_b.stop()

# Variables for case ID handling
last_case_id = None
current_case_id = None

# System states
conveyor_running = False
color_detection_enabled = False
color_detection_start_time = 0


def color_to_text(color):
    if color == Color.RED:
        return "RED"
    elif color == Color.YELLOW:
        return "YELLOW"
    elif color == Color.BLUE:
        return "BLUE"
    else:
        return "UNKNOWN"


def get_release_position(color):
    """
    Return release position based on detected color.
    """
    if color == Color.RED:
        return RED_RELEASE_POSITION
    elif color == Color.YELLOW:
        return YELLOW_RELEASE_POSITION
    elif color == Color.BLUE:
        return BLUE_RELEASE_POSITION
    else:
        return YELLOW_RELEASE_POSITION


def log_event(case_id, event, color="-"):
    print(str(watch.time()) + "," + str(case_id) + "," + event + "," + str(color))


def wait_until_color_leaves(max_wait=3000):
    timer = StopWatch()

    while C1.color() in TARGET_COLORS and timer.time() < max_wait:
        wait(50)


def robot_pickup_program(case_id, detected_color, detected_color_text):
    """
    Robot arm pickup program.
    Only the release position depends on the detected color.
    """

    log_event(case_id, "Robot pickup started", detected_color_text)

    # Select release position according to color
    release_position = get_release_position(detected_color)
    log_event(case_id, "Release position selected: " + str(release_position), detected_color_text)

    # Keep original calibration
    SPIN_MOTOR.reset_angle(angle=0)
    ARM_MOTOR.reset_angle(angle=0)
    GRAP_MOTOR.reset_angle(angle=0)

    # Grab brick
    GRAP_MOTOR.run_until_stalled(100, then=Stop.HOLD, duty_limit=80)
    log_event(case_id, "Brick grabbed by robot arm", detected_color_text)

    # Move arm up
    ARM_MOTOR.run_target(50, -50, wait=True)
    log_event(case_id, "Arm moved up", detected_color_text)
    wait(1000)

    # Rotate arm to color specific release position
    SPIN_MOTOR.run_target(50, release_position, wait=True)
    log_event(case_id, "Arm rotated to release position", detected_color_text)
    ARM_MOTOR.run_target(50, -35, wait=True)


    # Release brick
    GRAP_MOTOR.run_target(100, 0, wait=True)
    log_event(case_id, "Brick released by robot arm", detected_color_text)
    
    wait(1000)

    # Rotate back to 35
    SPIN_MOTOR.run_target(50, -8, wait=True)
    log_event(case_id, "Arm rotated back", detected_color_text)

    wait(200)

    # Move arm back down
    ARM_MOTOR.run_target(50, -5, wait=True)
    wait(400)
    # Rotate back to
    SPIN_MOTOR.run_target(50, 0, wait=True)
    log_event(case_id, "Arm rotated back to 0", detected_color_text)
    
    # Keep original spin motor re-calibration
    ARM_MOTOR.run_until_stalled(30, then=Stop.BRAKE, duty_limit=20)
    SPIN_MOTOR.run_until_stalled(50, then=Stop.BRAKE, duty_limit=50)

    log_event(case_id, "Arm returned home", detected_color_text)

    log_event(case_id, "Robot pickup finished", detected_color_text)


print("time_ms,case_id,event,color")
hub.light.on(Color.ORANGE)


while True:

    # Read case ID from Hub1
    received_case_id = hub.ble.observe(1)

    # Hub2 only starts when it receives a new case ID from Hub1
    if (
        received_case_id is not None
        and received_case_id != last_case_id
        and conveyor_running == False
        and current_case_id is None
    ):

        current_case_id = received_case_id
        last_case_id = received_case_id

        print("Hub2 received case ID:", current_case_id)
        log_event(current_case_id, "Case ID received from Hub1")

        # Start conveyor
        motor_b.run(NORMAL_SPEED)
        conveyor_running = True

        # Disable color detection at the beginning
        color_detection_enabled = False
        color_detection_start_time = watch.time() + START_IGNORE_TIME

        hub.light.on(Color.GREEN)

        log_event(current_case_id, "Conveyor started")


    # Enable color detection after conveyor has moved for a short time
    if conveyor_running and not color_detection_enabled:

        if watch.time() >= color_detection_start_time:
            color_detection_enabled = True
            log_event(current_case_id, "Color detection enabled")


    # Detect colors only after Hub1 signal and color detection is enabled
    if conveyor_running and color_detection_enabled and current_case_id is not None:

        detected = C1.color()

        if detected in TARGET_COLORS:

            detected_color_text = color_to_text(detected)

            log_event(current_case_id, "Target color detected on conveyor", detected_color_text)

            # Conveyor continues running for an adjustable time after detection
            wait(RUN_AFTER_DETECTION_TIME)
            log_event(current_case_id, "Conveyor run-after-detection finished", detected_color_text)

            # Stop conveyor after the adjustable running time
            motor_b.stop()
            conveyor_running = False
            color_detection_enabled = False

            log_event(current_case_id, "Conveyor stopped for robot pickup", detected_color_text)

            # Wait before robot arm starts
            wait(WAIT_BEFORE_ARM)
            log_event(current_case_id, "Wait before robot arm finished", detected_color_text)

            # Run robot arm pickup program
            robot_pickup_program(current_case_id, detected, detected_color_text)

            # Extra wait after robot arm finishes
            wait(EXTRA_WAIT_TIME)

            # Make sure the brick has left the sensor area
            wait_until_color_leaves()

            # Do not restart conveyor automatically
            motor_b.stop()

            log_event(current_case_id, "Hub2 process finished, waiting for next Hub1 signal", detected_color_text)

            # Reset Hub2 state
            current_case_id = None
            conveyor_running = False
            color_detection_enabled = False

            hub.light.on(Color.ORANGE)

    wait(50)