/*
 * ================================================================
 *  Project  : 2-DOF Planar Robotic Arm — Inverse Kinematics
 *  Platform : Arduino Uno / Nano (ATmega328P, 16 MHz)
 *  Library  : Servo.h (built-in — no installation required)
 *
 *  Author   : SIM-Lab Kenya — AI Training Program
 *  License  : MIT
 *
 *  Physical Setup:
 *    Servo 1 (Shoulder) → Pin 9
 *    Servo 2 (Elbow)    → Pin 10
 *    Link 1 length (L1) = 120 mm  (shoulder → elbow)
 *    Link 2 length (L2) =  90 mm  (elbow → end-effector tip)
 *
 *  Coordinate System:
 *    Origin (0, 0) is at the shoulder joint.
 *    +x is horizontal (forward), +y is vertical (upward).
 *
 *  Type in the Serial Monitor (9600 baud), then press Enter:
 *    120 60   → send the tip to x = 120 mm, y = 60 mm
 *    home     → both servos to 90°, and wait
 *    auto     → visit the waypoints again and again (also at the start)
 *
 *  IK Method: Geometric / Trigonometric (closed-form)
 *    - Two solutions exist for most targets (elbow-up, elbow-down)
 *    - This code uses the ELBOW-UP solution (negative sinTheta2)
 *
 *  IK Equations:
 *    cos(θ₂) = (x² + y² − L1² − L2²) / (2·L1·L2)
 *    θ₂       = atan2(−√(1 − cos²θ₂), cos(θ₂))       ← elbow-up
 *    θ₁       = atan2(y, x) − atan2(L2·sinθ₂, L1 + L2·cosθ₂)
 * ================================================================
 */

#include <Servo.h>      // Built-in servo PWM driver
#include <math.h>       // atan2(), sqrt(), cos(), sin(), abs()


// ── PIN DEFINITIONS ──────────────────────────────────────────────
const int SERVO_SHOULDER_PIN = 9;
const int SERVO_ELBOW_PIN    = 10;


// ── ARM GEOMETRY (millimetres) ───────────────────────────────────
// Change these to match your physical arm's link lengths.
const float L1 = 120.0;   // Length of link 1 (shoulder to elbow joint)
const float L2 =  90.0;   // Length of link 2 (elbow joint to tip)

// Workspace limits — target distance from shoulder must be within these.
const float MAX_REACH = L1 + L2;          // Arm fully extended  = 210 mm
const float MIN_REACH = abs(L1 - L2);     // Arm fully folded    =  30 mm


// ── ELBOW SIDE AND SERVO MOUNTING ────────────────────────────────
// true  = elbow-up:   with the target in front of the arm, the elbow is
//                     above the line from the shoulder to the target.
//                     It never goes below the shoulder.
// false = elbow-down: the elbow is below that line. It needs up to
//                     90 mm of free space under the shoulder.
const bool ELBOW_UP = true;

// Servo angle at which each IK angle is 0°. A servo turns only 180°, so
// each side needs its own mounting. See docs/WIRING.md.
const float SHOULDER_OFFSET = ELBOW_UP ?   0.0 : 90.0;  // link 1 level, pointing forward
const float ELBOW_OFFSET    = ELBOW_UP ? 180.0 :  0.0;  // link 2 in line with link 1


// ── SERVO OBJECTS ────────────────────────────────────────────────
Servo shoulderServo;   // Controls joint 1 (base rotation / shoulder)
Servo elbowServo;      // Controls joint 2 (elbow bend)


// ── DATA STRUCTURES ──────────────────────────────────────────────

/*
 * Point2D — a Cartesian target position for the end-effector.
 * Units: millimetres, relative to the shoulder joint (origin).
 */
struct Point2D {
  float x;
  float y;
};

/*
 * IKResult — output of the IK solver.
 * Contains both joint angles and a flag indicating whether
 * the target was reachable (inside the arm's workspace).
 */
struct IKResult {
  float theta1_deg;   // Shoulder angle in degrees (IK coordinate frame)
  float theta2_deg;   // Elbow angle in degrees (IK coordinate frame)
  bool  reachable;    // false = target is outside the arm's workspace
};


// ── WAYPOINTS ────────────────────────────────────────────────────
/*
 * A list of (x, y) positions for the arm tip to visit in sequence.
 * All units in millimetres. Origin is at the shoulder joint.
 * Adjust or extend this array to change the arm's movement path.
 */
const Point2D waypoints[] = {
  { 150.0,  80.0 },   // Waypoint A — extended upper-right region
  {  80.0, 150.0 },   // Waypoint B — upper area (arm more vertical)
  { 180.0,   0.0 },   // Waypoint C — straight ahead, level with the shoulder
  { 100.0, 100.0 },   // Waypoint D — mid-field diagonal
  {  60.0,  60.0 },   // Waypoint E — near origin; tests tight elbow fold
};

const int NUM_WAYPOINTS = sizeof(waypoints) / sizeof(waypoints[0]);


// ── FUNCTION: solveIK ────────────────────────────────────────────
/*
 * Compute shoulder (θ₁) and elbow (θ₂) angles for a given target.
 *
 * Approach: Geometric / closed-form — no iteration required.
 *
 * Step 1: Use the cosine rule to find cos(θ₂).
 *         The three sides of the triangle are L1, L2, and the
 *         straight-line distance from shoulder to target.
 *
 * Step 2: Take the square root of (1 − cos²θ₂) to get sin(θ₂).
 *         Its sign picks the solution: minus = elbow-UP (link 2
 *         bends down from the elbow), plus = elbow-DOWN.
 *         Use constrain() first — floating-point arithmetic can
 *         push cosTheta2 just outside [−1, 1], making sqrt() return NaN.
 *
 * Step 3: Use atan2() to get θ₂ in the correct quadrant.
 *         atan2(y, x) is preferred over acos() because it handles
 *         all four quadrants correctly.
 *
 * Step 4: Decompose θ₁ into two sub-angles and subtract them:
 *         - The angle from origin to target (atan2(y, x))
 *         - The angle the second link "offsets" the first
 *
 * Step 5: Convert radians → degrees for servo use.
 */
IKResult solveIK(float x, float y) {
  IKResult result;

  // Distance² from shoulder to target
  float distSq = x * x + y * y;
  float dist   = sqrt(distSq);

  // --- Reachability check ---
  // If the target is beyond the arm's stretch or inside its minimum
  // fold radius, there is no valid IK solution.
  if (dist > MAX_REACH || dist < MIN_REACH) {
    result.reachable = false;
    Serial.print("[IK] UNREACHABLE — distance from origin: ");
    Serial.print(dist);
    Serial.print(" mm  (valid range: ");
    Serial.print(MIN_REACH);
    Serial.print("–");
    Serial.print(MAX_REACH);
    Serial.println(" mm)");
    return result;
  }

  // --- Step 1: Cosine rule → cos(θ₂) ---
  float cosTheta2 = (distSq - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);

  // --- Step 2: Clamp and compute sin(θ₂) ---
  // Must clamp before sqrt() to avoid NaN on boundary targets.
  cosTheta2 = constrain(cosTheta2, -1.0f, 1.0f);
  float sinTheta2 = sqrt(1.0f - cosTheta2 * cosTheta2);
  if (ELBOW_UP) sinTheta2 = -sinTheta2;                  // elbow-up (−)

  // --- Step 3: θ₂ via atan2 ---
  float theta2_rad = atan2(sinTheta2, cosTheta2);

  // --- Step 4: θ₁ via atan2 decomposition ---
  float k1 = L1 + L2 * cosTheta2;
  float k2 = L2 * sinTheta2;
  float theta1_rad = atan2(y, x) - atan2(k2, k1);

  // --- Step 5: Radians → Degrees ---
  result.theta1_deg = theta1_rad * (180.0f / PI);
  result.theta2_deg = theta2_rad * (180.0f / PI);
  result.reachable  = true;

  return result;
}


// ── FUNCTION: ikAngleToServo ─────────────────────────────────────
/*
 * Convert an IK-frame angle (can be negative or > 90°) to a
 * physical servo angle, rounded to a whole degree because that
 * is all Servo.write() accepts.
 *
 * IK angles are in the arm's mathematical coordinate frame.
 * Physical servos have their own zero reference that depends on
 * how they are mounted.
 *
 * Parameters:
 *   ikDegrees — the angle from solveIK (degrees, any value)
 *   offset    — servo angle when IK angle = 0°
 *               (SHOULDER_OFFSET or ELBOW_OFFSET)
 *
 * Returns: the servo angle this needs. It can lie outside 0–180°.
 *          Never cut it off there: the arm would go somewhere else.
 *          Ask servoCanReach() and refuse the target instead.
 */
int ikAngleToServo(float ikDegrees, float offset) {
  return (int)lround(ikDegrees + offset);
}

bool servoCanReach(int servoAngle) {
  return servoAngle >= 0 && servoAngle <= 180;
}


// ── FUNCTION: smoothMove ─────────────────────────────────────────
/*
 * Move both servos from their current positions to new targets
 * using linear interpolation, so the arm glides rather than snaps.
 *
 * Parameters:
 *   fromS1, toS1  — shoulder servo: start and end angle
 *   fromS2, toS2  — elbow servo:    start and end angle
 *   steps         — how many interpolation steps (more = smoother)
 *   stepDelay     — milliseconds between steps (more = slower)
 *
 * Note: This is a blocking function — it occupies the CPU for
 * (steps × stepDelay) ms. For non-blocking motion, consider
 * a timer-based approach.
 */
void smoothMove(int fromS1, int toS1,
                int fromS2, int toS2,
                int steps = 40, int stepDelay = 20) {
  for (int i = 0; i <= steps; i++) {
    float t = (float)i / steps;               // Normalised t ∈ [0.0, 1.0]
    int s1 = (int)(fromS1 + t * (toS1 - fromS1));
    int s2 = (int)(fromS2 + t * (toS2 - fromS2));
    shoulderServo.write(s1);
    elbowServo.write(s2);
    delay(stepDelay);
  }
}


// ── GLOBAL STATE ─────────────────────────────────────────────────
int currentWaypoint = 0;
int prevS1 = 90;    // Last shoulder servo position (start at home)
int prevS2 = 90;    // Last elbow servo position (start at home)

bool tourRunning = true;          // true = visit the waypoints, false = wait for typing

char typedLine[32];               // What was typed so far, without the Enter
byte typedLength = 0;             // sizeof(typedLine) means: more than fits
unsigned long lastKeyTime = 0;
bool enterHintShown = false;


// ── FUNCTION: moveTo ─────────────────────────────────────────────
/*
 * Solve IK for (x, y) and glide there. If the arm cannot reach the
 * point, print why and leave both servos exactly where they are.
 *
 * Returns: true when the arm moved.
 */
bool moveTo(float x, float y) {
  // --- 1. Solve IK for this target ---
  IKResult ik = solveIK(x, y);
  if (!ik.reachable) return false;

  Serial.print("[IK]    θ₁ = "); Serial.print(ik.theta1_deg, 1);
  Serial.print("°    θ₂ = "); Serial.print(ik.theta2_deg, 1);
  Serial.println("°");

  // --- 2. Convert IK angles to servo angles ---
  int s1 = ikAngleToServo(ik.theta1_deg, SHOULDER_OFFSET);
  int s2 = ikAngleToServo(ik.theta2_deg, ELBOW_OFFSET);

  if (!servoCanReach(s1) || !servoCanReach(s2)) {
    Serial.print(F("[SERVO] UNREACHABLE — it needs S1 = ")); Serial.print(s1);
    Serial.print(F("° and S2 = ")); Serial.print(s2);
    Serial.println(F("°, a servo turns from 0° to 180°"));
    return false;
  }

  Serial.print("[SERVO] S1 = "); Serial.print(s1);
  Serial.print("°    S2 = "); Serial.print(s2);
  Serial.println("°");

  // --- 3. Move smoothly to the new position ---
  smoothMove(prevS1, s1, prevS2, s2, /*steps=*/40, /*stepDelay=*/20);

  // Save servo positions for the next smooth start
  prevS1 = s1;
  prevS2 = s2;
  return true;
}


// ── FUNCTION: readNumber ─────────────────────────────────────────
/*
 * Read one number from the text at p and move p behind it.
 * "80", "-12.5", "x=80" and "x 80" are all fine for label 'x'.
 *
 * Returns: false when there is no clean number, so that a typing
 *          mistake is never taken for 0.
 */
bool readNumber(const char*& p, char label, float& number) {
  while (*p == ' ' || *p == ',') p++;
  if (tolower(*p) == label) {
    p++;
    while (*p == ' ' || *p == '=') p++;
  }

  bool negative = (*p == '-');
  if (*p == '-' || *p == '+') p++;

  float digits = 0, divideBy = 1;
  bool hasDigit = false, afterPoint = false;
  for (; isdigit(*p) || (*p == '.' && !afterPoint); p++) {
    if (*p == '.') {
      afterPoint = true;
    } else {
      hasDigit = true;
      digits = digits * 10 + (*p - '0');
      if (afterPoint) divideBy *= 10;
    }
  }

  number = (negative ? -digits : digits) / divideBy;
  return hasDigit && (*p == ' ' || *p == ',' || *p == '\0');
}


// ── FUNCTION: handleTypedLine ────────────────────────────────────
/*
 * Do what was typed. Whatever it is, the person has taken over:
 * the tour stops, and a line that makes no sense moves nothing.
 */
void handleTypedLine() {
  bool tooLong = (typedLength == sizeof(typedLine));
  typedLine[tooLong ? 0 : typedLength] = '\0';
  typedLength = 0;

  if (strcasecmp(typedLine, "auto") == 0) {
    Serial.println(F("[AUTO]  Visiting the waypoints.\n"));
    tourRunning = true;
    return;
  }
  if (tourRunning) {
    tourRunning = false;
    Serial.println(F("[INPUT] The tour has stopped. Type auto to start it again."));
  }

  if (strcasecmp(typedLine, "home") == 0) {
    Serial.println(F("[HOME]  Both servos to 90°"));
    smoothMove(prevS1, 90, prevS2, 90);
    prevS1 = 90;
    prevS2 = 90;
    Serial.println(F("[DONE]  Holding position...\n"));
    return;
  }

  const char* p = typedLine;
  float x, y;
  if (readNumber(p, 'x', x) && readNumber(p, 'y', y) && *p == '\0') {
    Serial.print(F("[TARGET] Typed  x=")); Serial.print(x, 1);
    Serial.print(F(" mm  y=")); Serial.print(y, 1);
    Serial.println(F(" mm"));
    if (moveTo(x, y)) {
      Serial.println(F("[DONE]  Holding position...\n"));
    } else {
      Serial.println(F("[REFUSED] The arm stays where it is.\n"));
    }
    return;
  }

  Serial.println(F("[REFUSED] I cannot read that. The arm stays where it is."));
  Serial.println(F("  Type x and y in mm, for example: 120 60"));
  Serial.println(F("  Or type: home, auto\n"));
}


// ── FUNCTION: listenFor ──────────────────────────────────────────
/*
 * Wait for some milliseconds and collect what is typed meanwhile.
 * A finished line is handled at once, and that ends the waiting.
 */
void listenFor(unsigned long milliseconds) {
  unsigned long start = millis();
  while (millis() - start < milliseconds) {
    while (Serial.available() > 0) {
      char key = Serial.read();
      lastKeyTime = millis();
      if (key == '\n' || key == '\r') {
        while (typedLength > 0 && typedLength < sizeof(typedLine)
               && typedLine[typedLength - 1] == ' ') typedLength--;
        if (typedLength == 0) continue;   // An empty line asks for nothing
        enterHintShown = false;
        handleTypedLine();
        return;
      }
      if (typedLength == 0 && key == ' ') continue;
      if (typedLength < sizeof(typedLine)) typedLine[typedLength++] = key;
    }

    // The Serial Monitor can be set to send no Enter. Then nothing would
    // ever happen, so say what is missing.
    if (typedLength > 0 && !enterHintShown && millis() - lastKeyTime > 3000) {
      enterHintShown = true;
      Serial.println(F("[INPUT] Waiting for Enter. In the Serial Monitor choose \"New Line\".\n"));
    }
  }
}


// ── SETUP ────────────────────────────────────────────────────────
void setup() {
  Serial.begin(9600);
  Serial.println("========================================");
  Serial.println("  2-DOF IK Robotic Arm — Arduino");
  Serial.println("========================================");
  Serial.print("  L1 = "); Serial.print(L1); Serial.println(" mm");
  Serial.print("  L2 = "); Serial.print(L2); Serial.println(" mm");
  Serial.print("  Workspace: "); Serial.print(MIN_REACH);
  Serial.print(" – "); Serial.print(MAX_REACH); Serial.println(" mm");
  Serial.println(ELBOW_UP ? "  Elbow convention: UP (negative sinTheta2)"
                          : "  Elbow convention: DOWN (positive sinTheta2)");
  Serial.println("========================================\n");

  // Attach servos to their PWM pins
  shoulderServo.attach(SERVO_SHOULDER_PIN);
  elbowServo.attach(SERVO_ELBOW_PIN);

  // Move to home position. With the elbow-up mounting, link 1 then
  // stands straight up and link 2 points straight forward.
  Serial.println("[INIT] Moving to home position (90°, 90°)...");
  shoulderServo.write(90);
  elbowServo.write(90);
  delay(1500);   // Allow servos to reach home before starting waypoints
  Serial.println("[INIT] Ready.");
  Serial.println(F("[INPUT] Type x and y in mm, for example: 120 60. Or: home, auto\n"));
}


// ── FUNCTION: visitNextWaypoint ──────────────────────────────────
void visitNextWaypoint() {
  // --- 1. Get the current target waypoint ---
  Point2D target = waypoints[currentWaypoint];

  Serial.print("[TARGET] Waypoint ");
  Serial.print(currentWaypoint);
  Serial.print("  x="); Serial.print(target.x, 1);
  Serial.print(" mm  y="); Serial.print(target.y, 1);
  Serial.println(" mm");

  // --- 2. Go there, or skip it when it is out of reach ---
  if (moveTo(target.x, target.y)) {
    Serial.println("[DONE]  Holding position...\n");
  } else {
    Serial.println("[SKIP]  Waypoint skipped (unreachable).\n");
  }

  // --- 3. Advance to next waypoint (wraps around) ---
  currentWaypoint = (currentWaypoint + 1) % NUM_WAYPOINTS;
}


// ── LOOP ─────────────────────────────────────────────────────────
void loop() {
  if (tourRunning) visitNextWaypoint();

  // Hold the position for two seconds, or until something is typed
  listenFor(2000);
}
