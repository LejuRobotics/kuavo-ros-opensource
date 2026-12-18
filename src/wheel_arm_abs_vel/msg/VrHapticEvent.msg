std_msgs/Header header
uint64 event_seq
int64 generated_monotonic_ns

# Target controller hand mask (bitmask: 1=left, 2=right, 3=both).
uint8 HAND_LEFT=1
uint8 HAND_RIGHT=2
uint8 HAND_BOTH=3
uint8 hand_mask

# Standardized haptic patterns for PICO / Quest teleop feedback.
uint8 PATTERN_NONE=0
uint8 PATTERN_SHORT_1=1         # Single short pulse (Move mode active / Fold-arm locked)
uint8 PATTERN_SHORT_2=2         # Double short pulse (Work mode active / Fold-arm enabled)
uint8 PATTERN_WEAK_SHORT_1=3    # Single light short pulse (Dexhand gesture step / Work base linkage OFF)
uint8 PATTERN_WEAK_SHORT_2=4    # Double light short pulse (Work base linkage ON)
uint8 PATTERN_STRONG_SHORT_2=5  # Stronger double short pulse (Rejected / Joint limit / Unreachable)
uint8 PATTERN_LONG_1=6          # Single long pulse (Soft stop / Tracking loss / Comm fault)
uint8 pattern

# Recommended actuator parameters for OpenXR / PICO SDK haptic calls.
float32 amplitude              # Normalized intensity in [0.0, 1.0]
uint16 pulse_ms                # Duration of each vibration pulse in milliseconds
uint16 gap_ms                  # Pause between pulses when pulse_count > 1 (milliseconds)
uint8 pulse_count              # Number of pulses (1 or 2)

# Fault events (priority=2) preempt warnings (1) and confirmations (0).
uint8 PRIORITY_CONFIRM=0
uint8 PRIORITY_WARN=1
uint8 PRIORITY_FAULT=2
uint8 priority

# Machine-readable event tag (e.g. mode_move, mode_work, mode_rejected, fold_locked,
# fold_enabled, fold_rejected, gesture_next, gesture_prev, gesture_rejected,
# arm_limit_left, arm_limit_right, base_limit, torso_limit, soft_stop, tracking_loss).
string reason

# Optional Quest headset voice prompt (UDP 15170 RobotState.voice).
# voice_code == 0 means no voice prompt; pattern == PATTERN_NONE with voice_code > 0
# emits a voice-only event without triggering controller vibration.
uint32 VOICE_NONE=0
uint32 VOICE_READY_WORK=102
uint32 VOICE_MODE_MOVE=103
uint32 VOICE_MODE_WORK=104
uint32 VOICE_BASE_LINKAGE_ON=105
uint32 VOICE_BASE_LINKAGE_OFF=106
uint32 VOICE_FOLD_ARM_ON=107
uint32 VOICE_FOLD_ARM_LOCKED=108
uint32 VOICE_CALIBRATION_FAILED=201
uint32 VOICE_UNLOCK_FAILED=202
uint32 VOICE_BASE_NOT_STOPPED=203
uint32 VOICE_NEED_WORK_MODE=204
uint32 VOICE_NEED_SIDE_GRIP=205
uint32 VOICE_SOFT_STOP=301
uint32 VOICE_COMM_LOST=303
uint32 VOICE_TRACKING_LOST_LEFT=304
uint32 VOICE_TRACKING_LOST_RIGHT=305
uint32 VOICE_TRACKING_LOST_HEAD=306
uint32 VOICE_COMM_RECOVERED=307
uint32 VOICE_TRACKING_RECOVERED=308
uint32 voice_code
bool voice_interrupt
uint32 voice_ttl_ms
