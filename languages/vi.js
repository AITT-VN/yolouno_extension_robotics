Blockly.Msg.ROBOTICS_CAT_MOTORS = 'ĐỘNG CƠ';
Blockly.Msg.ROBOTICS_CAT_DC_MOTORS = 'Động cơ DC';
Blockly.Msg.ROBOTICS_CAT_SERVO_MOTORS = 'Động cơ Servo';
Blockly.Msg.ROBOTICS_CAT_MOVING = 'DI CHUYỂN';
Blockly.Msg.ROBOTICS_CAT_ROBOT_MOVING = 'Robot di chuyển';
Blockly.Msg.ROBOTICS_CAT_ROBOT_CONTROL = 'Điều khiển từ xa';
Blockly.Msg.ROBOTICS_CAT_SENSOR = 'SENSOR';
Blockly.Msg.ROBOTICS_CAT_ANGLE_SENSOR = 'Cảm biến góc';
Blockly.Msg.ROBOTICS_CAT_BAT_SENSOR = 'Cảm biến đo pin';
Blockly.Msg.ROBOTICS_CAT_FOLLOW_LINE = 'DÒ LINE'
Blockly.Msg.ROBOTICS_CAT_LINE_SENSOR = 'Cảm biến dò line I2C'
Blockly.Msg.ROBOTICS_CAT_LINE4_SENSOR = 'Cảm biến dò line 4 mắt'
Blockly.Msg.ROBOTICS_CAT_LINE5_SENSOR = 'Cảm biến dò line 5 mắt'
Blockly.Msg.ROBOTICS_CAT_LINE_CHECKPOINT = 'Dò line'
Blockly.Msg.ROBOTICS_CAT_LINE_PID = 'Cài đặt dò line'
Blockly.Msg.ROBOTICS_ON = "bật"
Blockly.Msg.ROBOTICS_OFF = "tắt"
Blockly.Msg.ROBOTICS_STOP = "dừng lại"
Blockly.Msg.ROBOTICS_BRAKE = "dừng và khóa bánh"
Blockly.Msg.ROBOTICS_MOTOR_BRAKE = "dừng và khóa"
Blockly.Msg.ROBOTICS_NONE = "không làm gì"
Blockly.Msg.ROBOTICS_SECONDS = "giây"
Blockly.Msg.ROBOTICS_ROUND = "vòng"
Blockly.Msg.ROBOTICS_DEGREE = "độ"
Blockly.Msg.ROBOTICS_FRONT_LEFT = "trái - trước"
Blockly.Msg.ROBOTICS_FRONT_RIGHT = "phải - trước"
Blockly.Msg.ROBOTICS_BACK_LEFT = "trái - sau"
Blockly.Msg.ROBOTICS_BACK_RIGHT = "phải - sau"
Blockly.Msg.ROBOTICS_WHEELS = "bánh xe"
Blockly.Msg.ROBOTICS_WIDTH = "chiều rộng"
Blockly.Msg.ROBOTICS_GET_ANGLE = "góc xoay"
Blockly.Msg.ROBOTICS_GET_TICKS = "encoder ticks"
Blockly.Msg.ROBOTICS_GET_SPEED = "tốc độ"
Blockly.Msg.ROBOTICS_ANGLE_SENSOR = "cảm biến góc"
Blockly.Msg.ROBOTICS_DPAD = "phím điều hướng"
Blockly.Msg.ROBOTICS_LEFT_JOYSTICK = "joystick trái"
Blockly.Msg.ROBOTICS_LEFT = "trái"
Blockly.Msg.ROBOTICS_RIGHT = "phải"
Blockly.Msg.ROBOTICS_DIR = "góc quay"
Blockly.Msg.ROBOTICS_DISTANCE = "khoảng cách kéo"
Blockly.Msg.ROBOTICS_MOTOR_INIT = "tạo %1 IN1 %2 IN2 %3"
Blockly.Msg.ROBOTICS_MOTOR_INIT1 = "tạo %1 IN1 %2 IN2 %3 PWM %4 STDBY %5"
Blockly.Msg.ROBOTICS_I2C_MOTOR_INIT1 = "tạo %1 cổng %2 %3 đảo chiều quay %4"
Blockly.Msg.ROBOTICS_I2C_MOTOR_RUN = "%1 quay tốc độ %2"
Blockly.Msg.ROBOTICS_I2C_MOTOR_ACTION = "%1 %2"
Blockly.Msg.ROBOTICS_I2C_MOTOR_SET_ENCODER = "%1 bật encoder rpm %2 ppr %3 tỉ số truyền %4"
Blockly.Msg.ROBOTICS_I2C_MOTOR_RUN_WAIT = "%1 quay tốc độ %4 %2 %3"
Blockly.Msg.ROBOTICS_I2C_MOTOR_STALLED = "%1 quay tốc độ %2 đến khi kẹt"
Blockly.Msg.ROBOTICS_I2C_MOTOR_RESET_TICKS = "%1 reset encoder ticks"
// điều khiển chính xác (vòng kín trong Motor Driver V3)
Blockly.Msg.ROBOTICS_CAT_PRECISE_MOTORS = 'Điều khiển chính xác (Motor Driver V3)';
Blockly.Msg.ROBOTICS_MOTOR_HOLD = "giữ vị trí"
Blockly.Msg.ROBOTICS_MOTOR_RUN_RPM = "%1 giữ tốc độ %2 vòng/phút"
Blockly.Msg.ROBOTICS_MOTOR_RUN_RPM_TOOLTIP = "Giữ tốc độ không đổi dù tải nặng hay pin yếu (PID trong Motor Driver V3). Cần khối bật encoder. Mạch khác: chạy không phản hồi với % tương ứng rpm của encoder."
Blockly.Msg.ROBOTICS_MOTOR_RUN_PRECISE = "%1 quay chính xác %2 %3 tốc độ %4 vòng/phút rồi %5"
Blockly.Msg.ROBOTICS_MOTOR_RUN_PRECISE_TOOLTIP = "Quay đúng góc/số vòng (số âm = quay ngược), tăng giảm tốc êm và dừng đúng đích (Motor Driver V3). Cần khối bật encoder. Mạch khác: giống khối quay theo độ/vòng."
Blockly.Msg.ROBOTICS_MOTOR_RUN_TARGET = "%1 quay tới góc %2 độ tốc độ %3 vòng/phút rồi %4"
Blockly.Msg.ROBOTICS_MOTOR_RUN_TARGET_TOOLTIP = "Quay tới góc tuyệt đối (0 = vị trí lúc reset encoder), tự chọn chiều quay. Cần khối bật encoder."
Blockly.Msg.ROBOTICS_MOTOR_HOLD_POSITION = "%1 giữ vị trí hiện tại"
Blockly.Msg.ROBOTICS_MOTOR_HOLD_POSITION_TOOLTIP = "Động cơ tự đẩy về để đứng yên tại chỗ như servo (Motor Driver V3). Mạch khác: dừng và khóa."
Blockly.Msg.ROBOTICS_MOTOR_STOP_SMOOTH = "%1 giảm tốc dừng êm rồi %2"
Blockly.Msg.ROBOTICS_MOTOR_STOP_SMOOTH_TOOLTIP = "Giảm tốc từ từ thay vì dừng ngay (Motor Driver V3, sau khối giữ tốc độ). Mạch khác: dừng ngay."
Blockly.Msg.ROBOTICS_MOTOR_TUNE = "%1 tự đo thông số (nhấc robot lên) lưu lại %2"
Blockly.Msg.ROBOTICS_MOTOR_TUNE_TOOLTIP = "Motor Driver V3 đo động cơ (khoảng 5 giây, chạy hết công suất hai chiều) và tự sửa encoder đếm ngược. Chọn lưu lại thì mạch nhớ cả khi tắt nguồn, mỗi động cơ chỉ cần làm một lần."
Blockly.Msg.ROBOTICS_MOTOR_SET_PID = "%1 cài đặt PID tốc độ Kp %2 Ki %3 Kd %4"
Blockly.Msg.ROBOTICS_MOTOR_SET_PID_TOOLTIP = "Hệ số vòng điều khiển trong Motor Driver V3. Mặc định Kp 20, Ki 5, Kd 1.5 hợp với đa số động cơ giảm tốc. Động cơ rung lắc thì giảm Kp. Mạch khác: bỏ qua."
Blockly.Msg.ROBOTICS_MOTOR_SET_CURRENT = "%1 giới hạn dòng %2 mA"
Blockly.Msg.ROBOTICS_MOTOR_SET_CURRENT_TOOLTIP = "Giới hạn dòng của cổng, 200 đến 1500 mA (Motor Driver V3). Mạch khác: bỏ qua."
Blockly.Msg.ROBOTICS_MOTOR_STATE = "%1 %2"
Blockly.Msg.ROBOTICS_MOTOR_STATE_DONE = "đã tới đích"
Blockly.Msg.ROBOTICS_MOTOR_STATE_STALLED = "bị kẹt"
// động cơ bước
Blockly.Msg.ROBOTICS_CAT_STEPPER_MOTORS = 'Động cơ bước (stepper)';
Blockly.Msg.ROBOTICS_STEPPER_INIT = "tạo %1 cổng %2 %3 số bước/vòng %4 đảo chiều %5"
Blockly.Msg.ROBOTICS_STEPPER_INIT_TOOLTIP = "Động cơ bước 2 cuộn dây (4 dây) cắm vào cổng STEP1 (dùng M1+M2) hoặc STEP2 (M3+M4). Số bước/vòng của đa số động cơ NEMA17 là 200. Khi dùng stepper thì không dùng động cơ DC ở hai cổng đó."
Blockly.Msg.ROBOTICS_STEPPER_CONFIG = "%1 chế độ bước %2 gia tốc %3 vòng/phút/giây"
Blockly.Msg.ROBOTICS_STEPPER_CONFIG_TOOLTIP = "Chế độ bước: cả bước (mặc định), nửa bước (êm hơn), vi bước 1/4..1/16 (Motor Driver V3). Gia tốc 0 = chạy ngay tốc độ đặt; động cơ có tải nên đặt gia tốc để không bị trượt bước."
Blockly.Msg.ROBOTICS_STEPPER_MODE_FULL = "cả bước"
Blockly.Msg.ROBOTICS_STEPPER_MODE_HALF = "nửa bước"
Blockly.Msg.ROBOTICS_STEPPER_MODE_WAVE = "1 pha (wave)"
Blockly.Msg.ROBOTICS_STEPPER_CURRENT = "%1 dòng chạy %2 mA dòng giữ %3 %%"
Blockly.Msg.ROBOTICS_STEPPER_CURRENT_TOOLTIP = "Dòng mỗi pha khi chạy (200..1500 mA, theo dòng định mức của động cơ) và dòng giữ khi đứng yên (% dòng chạy, 0 = thả trục). Chỉ Motor Driver V3."
Blockly.Msg.ROBOTICS_STEPPER_RUN = "%1 quay liên tục tốc độ %2 vòng/phút"
Blockly.Msg.ROBOTICS_STEPPER_RUN_TOOLTIP = "Quay liên tục, số âm = quay ngược. Tốc độ 0 = giảm tốc rồi dừng."
Blockly.Msg.ROBOTICS_STEPPER_MOVE = "%1 quay %2 %3 tốc độ %4 vòng/phút chờ xong %5"
Blockly.Msg.ROBOTICS_STEPPER_MOVE_TOOLTIP = "Quay thêm một số bước / độ / vòng (số âm = quay ngược) rồi giữ vị trí. Bỏ chọn chờ xong để chạy tiếp các lệnh khác trong lúc động cơ quay."
Blockly.Msg.ROBOTICS_STEPPER_MOVE_TO = "%1 quay tới góc %2 độ tốc độ %3 vòng/phút chờ xong %4"
Blockly.Msg.ROBOTICS_STEPPER_MOVE_TO_TOOLTIP = "Quay tới góc tuyệt đối (0 = vị trí lúc đặt vị trí = 0)."
Blockly.Msg.ROBOTICS_STEPPER_STEPS = "bước"
Blockly.Msg.ROBOTICS_STEPPER_STOP = "%1 %2"
Blockly.Msg.ROBOTICS_STEPPER_STOP_SMOOTH = "giảm tốc rồi dừng"
Blockly.Msg.ROBOTICS_STEPPER_STOP_NOW = "dừng ngay"
Blockly.Msg.ROBOTICS_STEPPER_RELEASE = "thả trục (ngắt dòng)"
Blockly.Msg.ROBOTICS_STEPPER_STOP_TOOLTIP = "Dừng động cơ và giữ vị trí bằng dòng giữ, hoặc ngắt dòng để trục quay tự do."
Blockly.Msg.ROBOTICS_STEPPER_RESET = "%1 đặt vị trí hiện tại = 0"
Blockly.Msg.ROBOTICS_STEPPER_POSITION = "vị trí (bước)"
Blockly.Msg.ROBOTICS_MOTOR_STATE_TOOLTIP = "Motor Driver V3: lần di chuyển gần nhất đã xong chưa, hoặc động cơ có bị dừng vì kẹt không. ORC Hub (firmware 1.3): bị kẹt = động cơ E1/E2 đang bị tắt vì kẹt. Mạch khác: đã tới đích = đúng, bị kẹt = sai."
Blockly.Msg.ROBOTICS_SERVO_INIT = "tạo %1 cổng %2 loại %3"
Blockly.Msg.ROBOTICS_SERVO_LIMIT = "%1 đặt giới hạn góc %2 - %3 %4"
Blockly.Msg.ROBOTICS_SERVO_ANGLE = "%1 xoay góc %2 tốc độ %3 %4"
Blockly.Msg.ROBOTICS_SERVO_STEP = "%1 xoay %2 độ %3"
Blockly.Msg.ROBOTICS_SERVO_SPIN = "%1 quay tốc độ %2 %3"
Blockly.Msg.ROBOTICS_ROBOT_INIT = "tạo robot %1 %2 %3 %4 %5 %6 %7 %8 bánh mecanum %9"
Blockly.Msg.ROBOTICS_ROBOT_CONFIG = "robot kích thước %1 %2 mm %3 %4 mm"
Blockly.Msg.ROBOTICS_ROBOT_MOVE = "robot %1"
Blockly.Msg.ROBOTICS_ROBOT_MOVE_DELAY = "robot %1 trong %2 %3 rồi%4"
Blockly.Msg.ROBOTICS_ROBOT_TURN_DELAYED = "robot %1 trong %2 %3 rồi%4"
Blockly.Msg.ROBOTICS_ROBOT_STOP = "robot %1"
Blockly.Msg.ROBOTICS_ROBOT_SET_SPEED = "robot tốc độ tối thiểu %2 tối đa %1 "
Blockly.Msg.ROBOTICS_ROBOT_USE_GYRO = "robot di chuyển chính xác dùng %1"
Blockly.Msg.ROBOTICS_ROBOT_SET_PID = "robot cài đặt PID di chuyển P %1 I %2 D %3 "
Blockly.Msg.ROBOTICS_ROBOT_SET_SPEED_RATIO = "robot cài đặt tỉ lệ tốc độ trái %1 phải %2 "
Blockly.Msg.ROBOTICS_ROBOT_SET_TURN_OFFSET = "robot cài đặt độ lệch xoay trái %1 phải %2"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_INIT = "robot bật chế độ gamepad với độ nhạy %1"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_SIDE_MOVE_MODE = "di chuyển ngang (mecanum) dùng %1"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_OFF = "robot %1 chế độ gamepad"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_PAUSE = "tạm dừng"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_RESTART = "bật lại"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_ON_BUTTON = "khi nút %1 trên gamepad được nhấn %2 %3"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_ON_BUTTON_TOOLTIP = "Thực hiện một tập lệnh khi nút trên gamepad hay OhStem App được nhấn."
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_READ_BUTTON = "nút %1 được nhấn"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_READ_JOYSTICK = "đọc joystick %1 %2"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_DRIVE_MODE = "chế độ lái gamepad %1"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_DRIVE_MODE_TOOLTIP = "Cách gamepad điều khiển robot. Màn hình Gamepad của OhStem App cũng đổi được chế độ này."
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEAR = "tốc độ tối đa của gamepad %1 %%"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEAR_TOOLTIP = "Tốc độ tối đa khi lái bằng gamepad, tính theo % tốc độ robot. Màn hình Gamepad của OhStem App và nút SHARE cũng đổi được (40, 70, 100 nếu không đặt khác)."
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEARS = "các mức tốc độ gamepad %1 %2 %3 %%"
Blockly.Msg.ROBOTICS_ROBOT_REMOTE_CONTROL_GEARS_TOOLTIP = "Các mức tốc độ tối đa (% tốc độ robot) nút SHARE chuyển qua. Màn hình Gamepad của OhStem App gửi các mức người dùng đặt ở đó."
Blockly.Msg.ROBOTICS_DRIVE_DPAD = "phím điều hướng"
Blockly.Msg.ROBOTICS_DRIVE_JOYSTICK = "joystick (kiểu xBot)"
Blockly.Msg.ROBOTICS_DRIVE_SPLIT = "2 joystick: trái tiến lùi, phải rẽ"
Blockly.Msg.ROBOTICS_DRIVE_TANK = "xe tăng: mỗi joystick một bên"
Blockly.Msg.ROBOTICS_ROBOT_ANGLE_SENSOR_INIT = "tạo cảm biến góc %1 calib ban đầu %2 mẫu"
Blockly.Msg.ROBOTICS_ROBOT_ANGLE_SENSOR_CALIB = "calib cảm biến góc %1 mẫu"
Blockly.Msg.ROBOTICS_ROBOT_READ_ANGLE_SENSOR = "đọc %1 cảm biến góc"
Blockly.Msg.ROBOTICS_ROBOT_READ_ALL_DATA = "tất cả thông số"
Blockly.Msg.ROBOTICS_ROBOT_GET_IMU = "đọc %1 trục %2"
Blockly.Msg.ROBOTICS_ROBOT_ANGLE_RESET = "reset cảm biến góc"
Blockly.Msg.ROBOTICS_ANGLE_SENSOR_CONFIG = "chọn hướng đặt ORC Hub / cảm biến góc %1"
Blockly.Msg.ROBOTICS_ROBOT_GET_BATTERY = "đọc mức pin"
Blockly.Msg.ROBOTICS_ROBOT_I2C_LINE_SENSOR_INIT = "bật cảm biến dò line I2C"
Blockly.Msg.ROBOTICS_ROBOT_DIGITAL_LINE_SENSOR_INIT = "bật cảm biến line loại digital %1 S1 %2 S2 %3 S3 %4"
Blockly.Msg.ROBOTICS_LINE_READ_ALL_MESSAGE0 = "cảm biến line S1 %1 S2 %2 S3 %3 S4 %4"
Blockly.Msg.ROBOTICS_ROBOT_LINE_SENSOR_READ = "cảm biến line đọc %1"
// Line array 5 mắt
Blockly.Msg.ROBOTICS_LINE5_READ_ALL_MESSAGE0 = "cảm biến line 5 mắt S1 %1 S2 %2 S3 %3 S4 %4 S5 %5"
Blockly.Msg.ROBOTICS_LINE5_POSITION = "vị trí line 5 mắt (-100 trái .. 100 phải)"
Blockly.Msg.ROBOTICS_LINE5_SET_WHITE_LED = "%1 led trắng line 5 mắt"
Blockly.Msg.ROBOTICS_LINE5_ALL = "tất cả"
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_LINE_UNTIL_CROSS = "dò line đến vạch ngang rồi %1"
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_END_LINE = "dò line đến cuối vạch đen rồi %1"
Blockly.Msg.ROBOTICS_ROBOT_TURN_UNTIL_LINE_DETECTED = "quay %1 đến vạch đen rồi %2"
Blockly.Msg.ROBOTICS_ROBOT_TURN_UNTIL_LINE_DETECTED_TOOLTIP = "Quay tại chỗ, bỏ qua vạch đang đứng, dừng khi gặp vạch kế tiếp và canh cho vạch vào giữa cảm biến. Ở ngã tư/chữ T đó là nhánh rẽ (~90°); ở vạch cắt ngang thì gặp chính vạch đó. Muốn quay đầu về đường cũ, dùng khối quay theo góc 180° rồi mới dò line."
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_LINE_BY_TIME = "dò line trong %1 giây rồi %2"
Blockly.Msg.ROBOTICS_ROBOT_FOLLOW_LINE_UNTIL = "dò line cho đến khi %1 rồi %2"
Blockly.Msg.ROBOTICS_LINE5_READ_MODE = "cảm biến line 5 mắt đọc %1 %2"
Blockly.Msg.ROBOTICS_LINE5_MODE_DIGITAL = "digital"
Blockly.Msg.ROBOTICS_LINE5_MODE_ANALOG = "analog"
// Cảm biến màu VEML6040 (độc lập với cảm biến dò line)
Blockly.Msg.ROBOTICS_CAT_COLOR_SENSOR = 'Cảm biến màu'
Blockly.Msg.ROBOTICS_COLOR_START = "bật cảm biến màu"
Blockly.Msg.ROBOTICS_COLOR_DETECT = "cảm biến màu phát hiện màu %1"
Blockly.Msg.ROBOTICS_COLOR_READ = "cảm biến màu đọc %1"
Blockly.Msg.ROBOTICS_COLOR_CALIBRATE = "cảm biến màu hiệu chỉnh màu %1"
Blockly.Msg.ROBOTICS_COLOR_BACKGROUND = "nền"
Blockly.Msg.ROBOTICS_COLOR_LINE = "vạch đen"
// line following settings
Blockly.Msg.ROBOTICS_LINE_SET_SPEED = "dò line tốc độ %1 vào cua %2"
Blockly.Msg.ROBOTICS_LINE_SET_PID = "dò line hệ số lái Kp %1 Kd %2"
Blockly.Msg.ROBOTICS_LINE_SET_MODE = "đọc cảm biến 5 mắt kiểu %1"
Blockly.Msg.ROBOTICS_LINE_CALIBRATE = "hiệu chuẩn cảm biến line 5 mắt (robot tự xoay) trong %1 giây"
Blockly.Msg.ROBOTICS_LINE_SENSOR_OFFSET = "khoảng cách từ cảm biến line đến trục bánh %1 mm"
Blockly.Msg.ROBOTICS_LINE_SENSOR_OFFSET_TOOLTIP = "Trước khi quay ở vạch, robot tiến thêm đúng khoảng cách này để trục bánh (tâm quay) lên tới chỗ cảm biến vừa thấy vạch. Chỉ dùng được khi động cơ có encoder (cắm cổng E1/E2). Robot không có encoder thì dùng khối tính theo giây bên dưới."
Blockly.Msg.ROBOTICS_LINE_TURN_OFFSET = "hoặc tiến thêm %1 giây trước khi quay ở vạch"
Blockly.Msg.ROBOTICS_LINE_TURN_OFFSET_TOOLTIP = "Cùng mục đích với khối khoảng cách ở trên nhưng tính theo thời gian, dành cho robot không có encoder: khi gặp vạch, robot dò line tiếp trong chừng này giây ở tốc độ vào cua rồi mới quay. Đặt 0 để tắt. Ví dụ cảm biến cách trục 10 cm thì thử 0.4 đến 0.6 giây rồi chỉnh theo thực tế."
Blockly.Msg.ROBOTICS_LINE_DEBUG = "%1 in dữ liệu dò line"

// Motor / servo protection (ORC Hub, Motor Driver V2 firmware 1.3)
Blockly.Msg.ROBOTICS_CAT_PROTECT = 'Bảo vệ động cơ (ORC Hub)';
Blockly.Msg.ROBOTICS_MOTOR_SET_VOLTAGE = "%1 điện áp định mức %2 V";
Blockly.Msg.ROBOTICS_MOTOR_SET_VOLTAGE_TOOLTIP = "Điện áp ghi trên động cơ (TT vàng: 6 V; JGA25-370 có bản 6 V và 12 V). Tốc độ 100% khi đó chỉ cấp đúng điện áp này, dù pin 2S hay 3S, nên động cơ 6 V không bị cháy khi dùng pin 3S. Cần firmware ORC Hub 1.3; mạch khác: bỏ qua.";
Blockly.Msg.ROBOTICS_MOTOR_STALL_PROTECT = "chống kẹt động cơ encoder (E1, E2): tắt sau %1 giây bị kẹt";
Blockly.Msg.ROBOTICS_MOTOR_STALL_PROTECT_TOOLTIP = "Động cơ cổng E1/E2 có điện nhưng encoder không quay quá số giây này thì mạch tắt động cơ 3 giây cho nguội (kẹt lại thì nghỉ lâu dần: 6, 12, 24 giây). Mặc định 3 giây; 0 = tắt chức năng. Dùng khối \"bị kẹt\" để biết động cơ đang bị tắt.";
Blockly.Msg.ROBOTICS_MOTOR_RAMP = "tăng tốc từ từ: từ dừng tới tối đa trong %1 ms";
Blockly.Msg.ROBOTICS_MOTOR_RAMP_TOOLTIP = "Động cơ M1, M2, E1, E2 đổi tốc độ từ từ thay vì đột ngột, đỡ giật hộp số khi khởi động và đổi chiều. 0 = tắt (mặc định). Robot dò line cần phản ứng nhanh thì để nhỏ (khoảng 100 ms) hoặc 0.";
Blockly.Msg.ROBOTICS_MOTOR_CMD_TIMEOUT = "dừng động cơ khi chương trình ngừng gửi lệnh quá %1 giây";
Blockly.Msg.ROBOTICS_MOTOR_CMD_TIMEOUT_TOOLTIP = "Nếu chương trình bị lỗi hoặc dừng mà động cơ vẫn đang chạy, mạch tự dừng M1, M2, E1, E2 sau số giây này. Đọc encoder hay pin cũng tính là còn liên lạc. Đừng đặt ngắn hơn khoảng chờ dài nhất trong chương trình. 0 = tắt (mặc định).";
Blockly.Msg.ROBOTICS_MOTOR_CLEAR_STALL = "%1 xóa trạng thái kẹt";
Blockly.Msg.ROBOTICS_MOTOR_CLEAR_STALL_TOOLTIP = "Xóa ghi nhớ kẹt của động cơ và thời gian nghỉ trở lại 3 giây. Động cơ đang nghỉ vẫn nghỉ cho hết thời gian.";
Blockly.Msg.ROBOTICS_SERVO_RELEASE = "%1 thả lỏng";
Blockly.Msg.ROBOTICS_SERVO_RELEASE_TOOLTIP = "Ngừng gửi xung: servo không giữ vị trí nữa, không còn ghì vào vật cản. Nên dùng khi tay gắp không cần giữ để servo khỏi nóng. Lệnh góc tiếp theo lại điều khiển servo bình thường.";
