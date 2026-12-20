Blockly.Msg.ROBOTICS_CAT_MOTORS = 'MOTOR';
Blockly.Msg.ROBOTICS_CAT_DC_MOTORS = 'DC Motor';
Blockly.Msg.ROBOTICS_CAT_SERVO_MOTORS = 'Servo';
Blockly.Msg.ROBOTICS_CAT_MOVING = 'ROBOT';
Blockly.Msg.ROBOTICS_CAT_ROBOT_MOVING = 'Robot setup and moving';
Blockly.Msg.ROBOTICS_CAT_ROBOT_CONTROL = 'Remote control';
Blockly.Msg.ROBOTICS_CAT_SENSOR = 'SENSOR';
Blockly.Msg.ROBOTICS_CAT_ANGLE_SENSOR = 'Angle sensor';
Blockly.Msg.ROBOTICS_CAT_BAT_SENSOR = 'Battery sensor';
Blockly.Msg.ROBOTICS_CAT_FOLLOW_LINE = 'LINE FOLLOW'
Blockly.Msg.ROBOTICS_CAT_LINE_SENSOR = 'I2C line sensor'
Blockly.Msg.ROBOTICS_CAT_LINE4_SENSOR = '4-Channel Line Sensor'
Blockly.Msg.ROBOTICS_CAT_LINE5_SENSOR = '5-Channel Line Sensor'
Blockly.Msg.ROBOTICS_CAT_LINE_CHECKPOINT = 'Follow line'
Blockly.Msg.ROBOTICS_CAT_LINE_PID = 'Line following settings'
Blockly.Msg.ROBOTICS_ON = "on"
Blockly.Msg.ROBOTICS_OFF = "off"
Blockly.Msg.ROBOTICS_STOP = "stop"
Blockly.Msg.ROBOTICS_BRAKE = "brake"
Blockly.Msg.ROBOTICS_MOTOR_BRAKE = "brake"
Blockly.Msg.ROBOTICS_NONE = "do nothing"
Blockly.Msg.ROBOTICS_SECONDS = "second(s)"
Blockly.Msg.ROBOTICS_ROUND = "round(s)"
Blockly.Msg.ROBOTICS_DEGREE = "degree(s)"
Blockly.Msg.ROBOTICS_FRONT_LEFT = "front - left"
Blockly.Msg.ROBOTICS_FRONT_RIGHT = "front - right"
Blockly.Msg.ROBOTICS_BACK_LEFT = "back - left"
Blockly.Msg.ROBOTICS_BACK_RIGHT = "back - right"
Blockly.Msg.ROBOTICS_WHEELS = "wheels"
Blockly.Msg.ROBOTICS_WIDTH = "width"
Blockly.Msg.ROBOTICS_GET_ANGLE = "angle"
Blockly.Msg.ROBOTICS_GET_TICKS = "encoder ticks"
Blockly.Msg.ROBOTICS_GET_SPEED = "speed"
Blockly.Msg.ROBOTICS_ANGLE_SENSOR = "angle sensor"
Blockly.Msg.ROBOTICS_DPAD = "dpad"
Blockly.Msg.ROBOTICS_LEFT_JOYSTICK = "left joystick"
Blockly.Msg.ROBOTICS_LEFT = "left"
Blockly.Msg.ROBOTICS_RIGHT = "right"
Blockly.Msg.ROBOTICS_DIR = "rotation angle"
Blockly.Msg.ROBOTICS_DISTANCE = "distance"
Blockly.Msg.ROBOTICS_MOTOR_INIT = "create %1 IN1 %2 IN2 %3"
Blockly.Msg.ROBOTICS_MOTOR_INIT1 = "create %1 IN1 %2 IN2 %3 PWM %4 STDBY %5"
Blockly.Msg.ROBOTICS_I2C_MOTOR_INIT1 = "create %1 port %2 %3 reversed %4"
Blockly.Msg.ROBOTICS_I2C_MOTOR_RUN = "%1 run speed %2"
Blockly.Msg.ROBOTICS_I2C_MOTOR_ACTION = "%1 %2"
Blockly.Msg.ROBOTICS_I2C_MOTOR_SET_ENCODER = "%1 set encoder rpm %2 ppr %3 ratio %4"
Blockly.Msg.ROBOTICS_I2C_MOTOR_RUN_WAIT = "%1 run speed %4 %2 %3"
Blockly.Msg.ROBOTICS_I2C_MOTOR_STALLED = "%1 run speed %2 until stalled"
Blockly.Msg.ROBOTICS_I2C_MOTOR_RESET_TICKS = "%1 reset encoder ticks"
// precise control (closed loop in Motor Driver V3)
Blockly.Msg.ROBOTICS_CAT_PRECISE_MOTORS = 'Precise control (Motor Driver V3)';
Blockly.Msg.ROBOTICS_MOTOR_HOLD = "hold position"
Blockly.Msg.ROBOTICS_MOTOR_RUN_RPM = "%1 keep speed %2 RPM"
Blockly.Msg.ROBOTICS_MOTOR_RUN_RPM_TOOLTIP = "Keeps the speed constant whatever the load or battery (PID in Motor Driver V3). Needs the 'set encoder' block. Other drivers: runs open loop at the matching % of the encoder's rpm."
Blockly.Msg.ROBOTICS_MOTOR_RUN_PRECISE = "%1 turn exactly %2 %3 speed %4 RPM then %5"
Blockly.Msg.ROBOTICS_MOTOR_RUN_PRECISE_TOOLTIP = "Turns by the given amount (negative = backwards) and stops on the target with a smooth ramp (Motor Driver V3). Needs the 'set encoder' block. Other drivers: same as 'run ... degree(s)'."
Blockly.Msg.ROBOTICS_MOTOR_RUN_TARGET = "%1 turn to angle %2 degree(s) speed %3 RPM then %4"
Blockly.Msg.ROBOTICS_MOTOR_RUN_TARGET_TOOLTIP = "Turns to an absolute angle (0 = where the encoder was reset), the shortest way. Needs the 'set encoder' block."
Blockly.Msg.ROBOTICS_MOTOR_HOLD_POSITION = "%1 hold current position"
Blockly.Msg.ROBOTICS_MOTOR_HOLD_POSITION_TOOLTIP = "The motor pushes back to stay where it is, like a servo (Motor Driver V3). Other drivers: brake."
Blockly.Msg.ROBOTICS_MOTOR_STOP_SMOOTH = "%1 slow down then %2"
Blockly.Msg.ROBOTICS_MOTOR_STOP_SMOOTH_TOOLTIP = "Ramps the speed down instead of stopping at once (Motor Driver V3, after 'keep speed'). Other drivers: stops right away."
Blockly.Msg.ROBOTICS_MOTOR_TUNE = "%1 auto-tune (lift the robot) save %2"
Blockly.Msg.ROBOTICS_MOTOR_TUNE_TOOLTIP = "Motor Driver V3 measures the motor (about 5 s, full power both ways) and fixes a reversed encoder. With 'save' the result stays on the driver after power off, so this is needed only once per motor."
Blockly.Msg.ROBOTICS_MOTOR_SET_PID = "%1 set speed PID Kp %2 Ki %3 Kd %4"
Blockly.Msg.ROBOTICS_MOTOR_SET_PID_TOOLTIP = "Gains of the Motor Driver V3 control loop. Defaults Kp 20, Ki 5, Kd 1.5 suit most geared motors. Lower Kp if the motor oscillates. Ignored on other drivers."
Blockly.Msg.ROBOTICS_MOTOR_SET_CURRENT = "%1 current limit %2 mA"
Blockly.Msg.ROBOTICS_MOTOR_SET_CURRENT_TOOLTIP = "Current limit of the port, 200 to 1500 mA (Motor Driver V3). Ignored on other drivers."
Blockly.Msg.ROBOTICS_MOTOR_STATE = "%1 %2"
Blockly.Msg.ROBOTICS_MOTOR_STATE_DONE = "reached target"
Blockly.Msg.ROBOTICS_MOTOR_STATE_STALLED = "is stalled"
// stepper motors
Blockly.Msg.ROBOTICS_CAT_STEPPER_MOTORS = 'Stepper motor';
Blockly.Msg.ROBOTICS_STEPPER_INIT = "create %1 port %2 %3 steps/rev %4 reversed %5"
Blockly.Msg.ROBOTICS_STEPPER_INIT_TOOLTIP = "Two-coil (4-wire) stepper on connector STEP1 (uses M1+M2) or STEP2 (M3+M4). Most NEMA17 motors have 200 steps per revolution. Do not drive DC motors on those two ports at the same time."
Blockly.Msg.ROBOTICS_STEPPER_CONFIG = "%1 step mode %2 acceleration %3 RPM/s"
Blockly.Msg.ROBOTICS_STEPPER_CONFIG_TOOLTIP = "Step mode: full (default), half (smoother), micro 1/4..1/16 (Motor Driver V3). Acceleration 0 = start at full speed; use a ramp with a load so the motor does not skip steps."
Blockly.Msg.ROBOTICS_STEPPER_MODE_FULL = "full step"
Blockly.Msg.ROBOTICS_STEPPER_MODE_HALF = "half step"
Blockly.Msg.ROBOTICS_STEPPER_MODE_WAVE = "wave (1 phase)"
Blockly.Msg.ROBOTICS_STEPPER_CURRENT = "%1 run current %2 mA hold current %3 %%"
Blockly.Msg.ROBOTICS_STEPPER_CURRENT_TOOLTIP = "Phase current while running (200..1500 mA, the motor's rated current) and while stopped (% of the run current, 0 = free shaft). Motor Driver V3 only."
Blockly.Msg.ROBOTICS_STEPPER_RUN = "%1 run continuously at %2 RPM"
Blockly.Msg.ROBOTICS_STEPPER_RUN_TOOLTIP = "Turns continuously, negative = backwards. 0 slows down to a stop."
Blockly.Msg.ROBOTICS_STEPPER_MOVE = "%1 turn %2 %3 speed %4 RPM wait %5"
Blockly.Msg.ROBOTICS_STEPPER_MOVE_TOOLTIP = "Turns by steps / degrees / rotations (negative = backwards), then holds. Untick wait to run other blocks while it turns."
Blockly.Msg.ROBOTICS_STEPPER_MOVE_TO = "%1 turn to angle %2 degree(s) speed %3 RPM wait %4"
Blockly.Msg.ROBOTICS_STEPPER_MOVE_TO_TOOLTIP = "Turns to an absolute angle (0 = where the position was reset)."
Blockly.Msg.ROBOTICS_STEPPER_STEPS = "step(s)"
Blockly.Msg.ROBOTICS_STEPPER_STOP = "%1 %2"
Blockly.Msg.ROBOTICS_STEPPER_STOP_SMOOTH = "slow down and stop"
Blockly.Msg.ROBOTICS_STEPPER_STOP_NOW = "stop now"
Blockly.Msg.ROBOTICS_STEPPER_RELEASE = "release (no current)"
Blockly.Msg.ROBOTICS_STEPPER_STOP_TOOLTIP = "Stops and holds the position with the hold current, or switches the current off so the shaft turns freely."
Blockly.Msg.ROBOTICS_STEPPER_RESET = "%1 set current position = 0"
Blockly.Msg.ROBOTICS_STEPPER_POSITION = "position (steps)"
Blockly.Msg.ROBOTICS_MOTOR_STATE_TOOLTIP = "Motor Driver V3: whether the last move is finished, or whether the motor was stopped because it was blocked. ORC Hub (firmware 1.3): stalled = the E1/E2 motor is switched off because it was blocked. Other drivers: reached = true, stalled = false."
Blockly.Msg.ROBOTICS_SERVO_INIT = "create %1 port %2 type %3"
Blockly.Msg.ROBOTICS_SERVO_LIMIT = "%1 limit angle %2 - %3 %4"
Blockly.Msg.ROBOTICS_SERVO_ANGLE = "%1 set angle %2 speed %3 %4"
Blockly.Msg.ROBOTICS_SERVO_STEP = "%1 turn angle by %2 degree %3"
Blockly.Msg.ROBOTICS_SERVO_SPIN = "%1 spin %2 %3"
Blockly.Msg.ROBOTICS_ROBOT_INIT = "init robot %1 %2 %3 %4 %5 %6 %7 %8 mecanum wheels %9"
Blockly.Msg.ROBOTICS_ROBOT_CONFIG = "robot size %1 %2 mm %3 %4 mm"
Blockly.Msg.ROBOTICS_ROBOT_MOVE = "robot %1"
Blockly.Msg.ROBOTICS_ROBOT_MOVE_DELAY = "robot %1 in %2 %3 then %4"
Blockly.Msg.ROBOTICS_ROBOT_TURN_DELAYED = "robot %1 in %2 %3 then %4"
Blockly.Msg.ROBOTICS_ROBOT_STOP = "robot %1"
Blockly.Msg.ROBOTICS_ROBOT_SET_SPEED = "robot set speed min %2 max %1 "
Blockly.Msg.ROBOTICS_ROBOT_USE_GYRO = "robot precised moving using %1"
Blockly.Msg.ROBOTICS_ROBOT_SET_PID = "robot set PID ratio P %1 I %2 D %3 "
Blockly.Msg.ROBOTICS_ROBOT_SET_SPEED_RATIO = "robot set ratio speed left %1 right %2 "
Blockly.Msg.ROBOTICS_ROBOT_SET_TURN_OFFSET = "robot set turn offset left %1 right %2"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_INIT = "gamepad sensitivity %1"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_SIDE_MOVE_MODE = "robot side move (mecanum only) using %1"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_OFF = "robot %1 gamepad control mode"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_PAUSE = "pause"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_RESTART = "resume"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_ON_BUTTON = "when gamepad button %1 pressed %2 %3"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_ON_BUTTON_TOOLTIP = "do some commands when button is pressed"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_READ_BUTTON = "button %1 is pressed"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_READ_JOYSTICK = "read joystick %1 %2"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_DRIVE_MODE = "gamepad drive mode %1"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_DRIVE_MODE_TOOLTIP = "How the gamepad drives the robot. The OhStem App's Gamepad screen changes it too."
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEAR = "gamepad top speed %1 %%"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEAR_TOOLTIP = "Top speed when driving with the gamepad, in % of the robot speed. The OhStem App's Gamepad screen and the SHARE button change it too (40, 70, 100 unless set otherwise)."
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEARS = "gamepad speed gears %1 %2 %3 %%"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEARS_TOOLTIP = "The top speeds (% of the robot speed) the SHARE button steps through. The OhStem App's Gamepad screen sends the ones set there."
Blockly.Msg.ROBOTICS_DRIVE_DPAD = "dpad"
Blockly.Msg.ROBOTICS_DRIVE_JOYSTICK = "joystick (xBot)"
Blockly.Msg.ROBOTICS_DRIVE_SPLIT = "2 joysticks: left drives, right steers"
Blockly.Msg.ROBOTICS_DRIVE_TANK = "tank: one joystick per side"
Blockly.Msg.ROBOTICS_ROBOT_ANGLE_SENSOR_INIT = "angle sensor %1 start calib %2 samples"
Blockly.Msg.ROBOTICS_ROBOT_ANGLE_SENSOR_CALIB = "angle sensor calib %1 samples"
Blockly.Msg.ROBOTICS_ROBOT_READ_ANGLE_SENSOR = "read %1 angle sensor"
Blockly.Msg.ROBOTICS_ROBOT_READ_ALL_DATA = "all data"
Blockly.Msg.ROBOTICS_ROBOT_GET_IMU = "read %1 axis %2"
Blockly.Msg.ROBOTICS_ROBOT_ANGLE_RESET = "reset angle sensor"
Blockly.Msg.ROBOTICS_ANGLE_SENSOR_CONFIG = "set ORC Hub / angle sensor direction %1"
Blockly.Msg.ROBOTICS_ROBOT_GET_BATTERY = "battery voltage"
Blockly.Msg.ROBOTICS_ROBOT_I2C_LINE_SENSOR_INIT = "init I2C line sensor"
Blockly.Msg.ROBOTICS_ROBOT_DIGITAL_LINE_SENSOR_INIT = "set digital line sensor %1 S1 %2 S2 %3 S3 %4"
Blockly.Msg.ROBOTICS_LINE_READ_ALL_MESSAGE0 = "line sensor detects S1 %1 S2 %2 S3 %3 S4 %4"
Blockly.Msg.ROBOTICS_ROBOT_LINE_SENSOR_READ = "read line sensor %1"
// 5-channel line array
Blockly.Msg.ROBOTICS_LINE5_READ_ALL_MESSAGE0 = "5-ch line sensor detects S1 %1 S2 %2 S3 %3 S4 %4 S5 %5"
Blockly.Msg.ROBOTICS_LINE5_POSITION = "5-ch line position (-100 left .. 100 right)"
Blockly.Msg.ROBOTICS_LINE5_SET_WHITE_LED = "%1 5-ch white led"
Blockly.Msg.ROBOTICS_LINE5_ALL = "all"
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_LINE_UNTIL_CROSS = "follow line until cross then %1"
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_END_LINE = "follow line to end then %1"
Blockly.Msg.ROBOTICS_ROBOT_TURN_UNTIL_LINE_DETECTED = "turn %1 until line detected then %2"
Blockly.Msg.ROBOTICS_ROBOT_TURN_UNTIL_LINE_DETECTED_TOOLTIP = "Turns in place, ignores the line it starts on, stops on the next line with it centred under the sensor. At a crossing or T that is the branch (~90°); at a plain bar it is the bar itself. To turn back onto the line you came from, turn 180° by angle first."
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_LINE_BY_TIME = "follow line in %1 second(s) then %2"
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_LINE_UNTIL = "follow line until %1 then %2"
Blockly.Msg.ROBOTICS_LINE5_READ_MODE = "5-ch line sensor read %1 %2"
Blockly.Msg.ROBOTICS_LINE5_MODE_DIGITAL = "digital"
Blockly.Msg.ROBOTICS_LINE5_MODE_ANALOG = "analog"
// VEML6040 color sensor (independent from the line sensor)
Blockly.Msg.ROBOTICS_CAT_COLOR_SENSOR = 'Color sensor'
Blockly.Msg.ROBOTICS_COLOR_START = "turn on color sensor"
Blockly.Msg.ROBOTICS_COLOR_DETECT = "color sensor detects %1"
Blockly.Msg.ROBOTICS_COLOR_READ = "read color sensor %1"
Blockly.Msg.ROBOTICS_COLOR_CALIBRATE = "color sensor calibrate color %1"
Blockly.Msg.ROBOTICS_COLOR_BACKGROUND = "background"
Blockly.Msg.ROBOTICS_COLOR_LINE = "black line"
// line following settings
Blockly.Msg.ROBOTICS_LINE_SET_SPEED = "line following speed %1 curves %2"
Blockly.Msg.ROBOTICS_LINE_SET_PID = "line following gains Kp %1 Kd %2"
Blockly.Msg.ROBOTICS_LINE_SET_MODE = "read 5-ch line sensor as %1"
Blockly.Msg.ROBOTICS_LINE_CALIBRATE = "calibrate 5-ch line sensor (robot spins) for %1 seconds"
Blockly.Msg.ROBOTICS_LINE_SENSOR_OFFSET = "line sensor to wheel axle distance %1 mm"
Blockly.Msg.ROBOTICS_LINE_SENSOR_OFFSET_TOOLTIP = "Before turning at a crossing the robot drives on by this much, so the wheel axle - the centre of the turn - reaches where the sensor saw the bar. Needs encoder motors (ports E1/E2); without them use the seconds block below."
Blockly.Msg.ROBOTICS_LINE_TURN_OFFSET = "or drive on %1 seconds before turning at a bar"
Blockly.Msg.ROBOTICS_LINE_TURN_OFFSET_TOOLTIP = "Same purpose as the distance block above but timed, for robots without encoders: at a crossing the robot keeps following the line for this many seconds at the curve speed before it turns. Set 0 to switch it off. With the sensor 10 cm ahead of the axle, start around 0.4 to 0.6 seconds and tune."
Blockly.Msg.ROBOTICS_LINE_DEBUG = "%1 line following debug print"

// Motor / servo protection (ORC Hub, Motor Driver V2 firmware 1.3)
Blockly.Msg.ROBOTICS_CAT_PROTECT = 'Motor protection (ORC Hub)';
Blockly.Msg.ROBOTICS_MOTOR_SET_VOLTAGE = "%1 rated voltage %2 V";
Blockly.Msg.ROBOTICS_MOTOR_SET_VOLTAGE_TOOLTIP = "Voltage written on the motor (yellow TT: 6 V; JGA25-370 comes in 6 V and 12 V). Speed 100% then gives only this voltage whatever the battery (2S or 3S), so a 6 V motor does not burn on a 3S pack. Needs ORC Hub firmware 1.3; ignored on other drivers.";
Blockly.Msg.ROBOTICS_MOTOR_STALL_PROTECT = "encoder motor stall protection (E1, E2): switch off after %1 s blocked";
Blockly.Msg.ROBOTICS_MOTOR_STALL_PROTECT_TOOLTIP = "When an E1/E2 motor is powered but its encoder does not turn for this long, the board switches it off for 3 s to cool down (longer after each new stall: 6, 12, 24 s). Default 3 s; 0 = off. The \"is stalled\" block tells when a motor is switched off.";
Blockly.Msg.ROBOTICS_MOTOR_RAMP = "smooth speed changes: stop to full in %1 ms";
Blockly.Msg.ROBOTICS_MOTOR_RAMP_TOOLTIP = "M1, M2, E1, E2 change speed gradually instead of at once, which spares the gearbox at start-up and when reversing. 0 = off (default). Keep it small (about 100 ms) or 0 for fast line followers.";
Blockly.Msg.ROBOTICS_MOTOR_CMD_TIMEOUT = "stop the motors when the program sends nothing for %1 s";
Blockly.Msg.ROBOTICS_MOTOR_CMD_TIMEOUT_TOOLTIP = "If the program crashes or stops while motors run, the board stops M1, M2, E1, E2 after this time. Reading encoders or the battery counts as contact. Do not set it shorter than the longest wait in the program. 0 = off (default).";
Blockly.Msg.ROBOTICS_MOTOR_CLEAR_STALL = "%1 clear stall state";
Blockly.Msg.ROBOTICS_MOTOR_CLEAR_STALL_TOOLTIP = "Forgets the stalls of this motor and sets the cool-down back to 3 s. A motor cooling down stays off until its time is over.";
Blockly.Msg.ROBOTICS_SERVO_RELEASE = "%1 release";
Blockly.Msg.ROBOTICS_SERVO_RELEASE_TOOLTIP = "Stops the pulses: the servo no longer holds its position or pushes against an obstacle. Use it when a gripper does not need to hold, so the servo does not heat up. The next angle command drives it again.";
