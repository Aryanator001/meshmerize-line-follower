# config.py v6 - 8 real sensors, T-junction fix
# Only channels 0-7 are trusted. 0 = rightmost, 7 = leftmost reachable.

# ---------------- PINS ----------------
SEL_PINS = (11, 12, 13, 10)   # S3 moved off dead GP14 -> GP10
MUX_EN   = 15
SIG_PIN  = 28
LED_PIN  = 20

# ---------------- DISPLAY (0.96" SSD1306 OLED, I2C0) ----------------
USE_DISPLAY = True     # False = bot ignores the display completely
OLED_SDA  = 8          # GP8
OLED_SCL  = 9          # GP9
OLED_ADDR = 0x3C
BOT_NAME  = 'FXCK'  # up to 8 chars shows large; longer shows small

STBY = 22
AIN1, AIN2, PWMA = 18, 19, 21
BIN1, BIN2, PWMB = 17, 16, 26
LEFT_IS_A    = False
INVERT_LEFT  = False
INVERT_RIGHT = True
PWM_FREQ = 20000

# ---------------- ENCODERS ----------------
ENC_L_A, ENC_L_B = 2, 3       # left motor  C1, C2
ENC_R_A, ENC_R_B = 4, 5       # right motor C1, C2
ENC_INVERT_L = True
ENC_INVERT_R = False           # right motor is mounted mirrored, like INVERT_RIGHT
COUNTS_PER_REV = 390            # measure with test_encoders.py, then fill in
WHEEL_DIAM_MM  = 30            # measure your wheel, then fill in

# ---------------- SENSOR LAYOUT (8 real channels) ----------------
NUM_REAL     = 16
LINE_IS_HIGH = False           # white ~15-18, black ~80-96

FOLLOW_FIRST, FOLLOW_LAST = 4, 11   # full 16-sensor front arc, now that S3 works
CENTER_POS = (FOLLOW_FIRST + FOLLOW_LAST) * 500   # = 7500
CENTER     = (6, 7, 8, 9)
MID        = (7, 8)
LEFT_SIDE  = (12, 13, 14, 15)
RIGHT_SIDE = (0, 1, 2, 3)
FRONT      = (4, 5, 6, 7, 8, 9, 10, 11)

ON    = 500
NOISE = 150
MIN_SPAN = 4000
SIDE_MIN   = 2
FRONT_WIDE = 8
END_COUNT  = 15               # of 16 real sensors - near-total width, not just a wide crossbar
END_CONFIRM = 20              # consecutive clean reads required - NO fallback exists anymore;
                              # this is the ONLY way 'E' is ever returned.

# ---------------- STRATEGY ----------------
HAND = 'R'   # insider info: this zonal track favours right-first; left loops
MAX_DECISIONS = 60   # safety cap - real mazes finish well under this; a true
                      # loop would otherwise burn the whole dry-run window
UTURN_LEFT = True
FOLLOW_ONLY = False
DEBUG = False

# ---------------- SPEEDS ----------------
DRY_SPEED      = 350
DRY_SCAN_SPEED = 200
RUN_SPEED      = 1000
RUN_SCAN_SPEED = 200
TURN_SPEED     = 300
CAL_SPEED      = 180
ALIGN_SPEED    = 200

# ---------------- PID ----------------
KP = 0.08
KD = 0.5


# ---------------- SPEED CONTROL (encoder PI) ----------------
USE_SPEED_CTL    = True    # False = old open-loop behaviour
SPEED_MM_PER_CMD = 0.75    # 1 command unit = 0.75 mm/s  (cmd 600 -> 450 mm/s)
SPEED_DT_US      = 10000   # speed loop update period
SPEED_KP         = 0.05    # duty units per (count/s) of error
SPEED_KI         = 1.5
SPEED_I_MAX      = 200     # clamp on the integral correction (duty units)
WHEEL_TRIM = 0.0     # + speeds up LEFT target, - speeds up RIGHT target (fraction, e.g. 0.01 = 1%)

# ---------------- TIMINGS ----------------
BOOT_WINDOW_MS  = 1500
CAL_MS          = 600
CAL_SWEEPS      = 4
AXLE_MS         = 60          # drive forward after scan when straight exists
BACKUP_MS       = 50          # back up after scan when NO straight (T-junction fix)
STOP_MS         = 30
TURN_MIN_MS     = 80
UTURN_MIN_MS    = 220
TURN_TIMEOUT_MS = 2000
TURN_BRAKE_MS   = 25
SETTLE_MS       = 300
SETTLE_ERR      = 400
ARM_MS          = 150
SCAN_PASS_MS    = 400
SCAN_TIMEOUT_MS = 900
DEAD_CONFIRM    = 11
DEAD_ERR_MAX    = 1500
RECOVER_MS      = 1100        # was 800 - wider pivot search before giving up to a human
END_PUSH_MS     = 500         # was 250 - box is 400mm, bot is ~220mm: push further in
CAL_FILE  = 'cal.json'
PATH_FILE = 'path.json'
