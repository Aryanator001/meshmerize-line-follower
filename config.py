# config.py - every pin and every tunable number lives here.
# Tune these on your practice track, then FREEZE the code before depositing the bot.

# ---------------- PINS (your wiring) ----------------
SEL_PINS = (11, 12, 13, 14)   # ARC-16 S0, S1, S2, S3
MUX_EN   = 15                 # ARC-16 E (active LOW)
SIG_PIN  = 28                 # ARC-16 SIG via 10k/20k divider -> ADC2
LED_PIN  = 20                 # RED LED (GP20 -> 330R -> LED -> GND). Rulebook requires a red LED!

STBY = 22
AIN1, AIN2, PWMA = 18, 19, 21   # channel A = RIGHT motor
BIN1, BIN2, PWMB = 17, 16, 26   # channel B = LEFT motor
LEFT_IS_A    = False
INVERT_LEFT  = False
INVERT_RIGHT = True            # A channel is mounted mirrored -> inverted
PWM_FREQ = 20000

# ---------------- SENSOR LAYOUT ----------------
# ARC-16: index 0 = RIGHTMOST, 15 = LEFTMOST. Verify with test_sensors.py.
LINE_IS_HIGH = False           # True if WHITE line gives a HIGHER raw reading than black
FOLLOW_FIRST, FOLLOW_LAST = 4, 11   # front-arc sensors used for PID position
CENTER_POS = (FOLLOW_FIRST + FOLLOW_LAST) * 500
CENTER     = (6, 7, 8, 9)     # "is there a line straight ahead?"
MID        = (7, 8)           # stop a pivot turn when these see the new line
LEFT_SIDE  = (12, 13, 14, 15) # left branch detectors (incl. left wing tip)
RIGHT_SIDE = (0, 1, 2, 3)     # right branch detectors (incl. right wing tip)

ON    = 500      # normalized 0..1000; above = white
NOISE = 150      # ignore readings below this in the PID position
MIN_SPAN = 4000  # raw (0..65535) white-black difference; below = weak sensor warning
WIDE_COUNT = 6   # >= this many whites = a junction is starting (30mm line covers ~4)
END_COUNT  = 15  # >= this many whites = END box (a cross junction can't light this many on the arc)
END_CONFIRM = 10  # consecutive reads

# ---------------- STRATEGY ----------------
HAND = 'L'       # 'L' = left-hand rule, 'R' = right-hand rule
UTURN_LEFT = True
FOLLOW_ONLY = False   # True = just PID follow forever (for tuning KP/KD)
DEBUG = True          # writes log.txt on dead-ends/finish. Set False before the event

# ---------------- SPEEDS (0..1000) ----------------
DRY_SPEED      = 400
DRY_SCAN_SPEED = 250
RUN_SPEED      = 600
RUN_SCAN_SPEED = 350
TURN_SPEED     = 350
CAL_SPEED      = 300
ALIGN_SPEED    = 220

# ---------------- PID ----------------
KP = 0.07
KD = 0.5

# ---------------- TIMINGS (ms) ----------------
BOOT_WINDOW_MS  = 800   # press BOOTSEL during this blink window -> calibration mode
CAL_MS          = 450   # one side of the calibration sweep
CAL_SWEEPS      = 3
AXLE_MS         = 60    # roll after scan so the wheel axle sits on the junction centre
BLIND_90_MS     = 80    # spin blindly this long before looking for the new line
BLIND_180_MS    = 250
TURN_TIMEOUT_MS = 1500
TURN_BRAKE_MS   = 25    # reverse pulse after a pivot to kill overshoot
ARM_MS          = 80    # ignore junction sensors this long after a turn
SCAN_TIMEOUT_MS = 600
DEAD_CONFIRM    = 4     # consecutive all-black reads = line ended
DEAD_ERR_MAX    = 1500  # only call it a dead end if we were centred (else it's a drift)
RECOVER_MS      = 700
END_PUSH_MS     = 250   # drive this far into the END box before stopping

CAL_FILE  = 'cal.json'
PATH_FILE = 'path.json'
