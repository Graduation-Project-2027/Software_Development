# Stack light, buzzer and NeoPixel lights request (CAN frame BODY_CMD, 0x020).
# Publish it at 1 Hz or faster: the CAN bridge falls back to LIGHT_IDLE / BUZZER_OFF after
# indicator_timeout. The bridge shows LIGHT_MOVING by itself while the wheels are commanded
# and LIGHT_FAULT on a drive fault. A latched e-stop always overrides the request
# (red blinking, handled by the controller without the Pi).

uint8 LIGHT_IDLE = 0     # green steady
uint8 LIGHT_MOVING = 1   # green steady + amber blinking
uint8 LIGHT_PAUSED = 2   # amber steady
uint8 LIGHT_FAULT = 3    # red steady

uint8 BUZZER_OFF = 0
uint8 BUZZER_SLOW = 1    # one short beep per second (travel alarm)
uint8 BUZZER_FAST = 2    # 5 Hz beeping (lifting, warning)

# What the mission is doing, for the NeoPixel bars (STM32_CANbus_Embedded/Libraries/amr_lights).
uint8 PHASE_UNKNOWN = 0   # the lights go by `light`
uint8 PHASE_IDLE = 1
uint8 PHASE_DRIVING = 2
uint8 PHASE_DOCKING = 3   # centring under a rack, or pushing one into its slot
uint8 PHASE_LIFTING = 4
uint8 PHASE_LOWERING = 5
uint8 PHASE_PAUSED = 6
uint8 PHASE_ERROR = 7
uint8 PHASE_DONE = 8      # mission finished: send for a few seconds
uint8 PHASE_MANUAL = 9    # driven from the GUI joystick

uint8 FLAG_CARRYING = 1   # a rack is on the lift
uint8 FLAG_FLEET_HOLD = 2 # waiting for another robot

# Pi health for the system light bar. The CAN bridge adds "mission manager running" itself.
uint8 HEALTH_LIDARS = 2      # every lidar publishing
uint8 HEALTH_LOCALISED = 4   # map -> base_footprint available
uint8 HEALTH_ODOM = 8        # fused odometry publishing

uint8 light
uint8 buzzer
uint8 phase
uint8 flags
uint8 health
