/*
  FinalDemo_6InchFix.ino  -  SEED Lab Group 16, Final Demo

  6 INCH FIX version (Nov 23): copy of FinalDemo_CheckAngle (TurnDeg 95,
  StopDistFt 1.3, FinalFinalStopFt 1.0). One change, search "6INCH:":
  after a turn, if the long first look does NOT see the next marker, the robot
  creeps straight forward CreepDistIn (6 in) at CreepSpeed, stops, and looks
  again (long look). NO SPIN SEARCH after the first marker: every marker is
  about 90 deg from the last, so it keeps creep + look until it sees the next
  one. If the Pi sees the marker while creeping, it stops and goes to
  STOP -> ALIGN like normal. (The spin search is only used for the first marker.)
  MAXDIST: any marker the Pi says is more than MaxMarkerFt (5 ft) away is ignored.
  MAXDIST FIX (Nov 23): the Pi's distance is a 7-frame median, so the distance in
  the FIRST packet that sees a marker is stale (old marker, or 0). The 5 ft check
  is now done only in STOP, after the robot is still and the Pi has sent a NEW
  distance. SEARCH and CREEP stop on any detection like before. If no new
  distance comes within the STOP timeout, the marker is used anyway (no 5 ft check).
  Once a distance is rejected as too far, SEARCH/CREEP ignore detections while the
  Pi keeps sending that same distance, so the robot moves on instead of looping.
  New state CREEP = 10 in the serial log (all other numbers unchanged).

  ----- notes from FinalDemo_CheckAngle below -----
  FinalDemo_CheckAngle.ino

  CHECK ANGLE version (Nov 20): copy of FinalDemo_UPDATED with ONE difference
  (search "CHECKANGLE:"): after every 90 deg turn the robot goes back to SEARCH
  instead of driving straight. The next marker should already be in frame, so the
  first look (straight ahead, no step) finds it, then STOP -> ALIGN -> LOOK re-centers
  it before driving. This keeps the robot aligned at every marker.
  The first look after a turn lasts up to NextLookTimeout (not SearchPause = 0.03 s),
  so it doesn't step away before the Pi has sent a packet.
  Small extra so the align uses the NEW marker: after a turn, STOP waits until the
  Pi sends a new distance (its 7-frame median), up to NextLookTimeout.

  ----- notes from FinalDemo_UPDATED below -----

  Purpose: follow a course of ArUco markers. At each marker the robot drives up,
  reads the arrow next to it (green = left, red = right), turns 90 deg that way,
  and then searches for and drives to the NEXT marker. It keeps doing this until
  it reaches a marker with NO arrow (just the ArUco), and stops there.

  Based on Demo2_Optimized_Rolling (laptop copy, Nov 12: 60 deg search steps,
  phidot_max 2.5, rhodot_max 1.3, 98 deg turn). Controllers, gains, I2C packet
  and serial log are unchanged. Search for "FINAL:" to see every change.

  What changed vs. Demo 2 (FINAL:)
    1. No TrialType. Every marker gets the arrow read (old trial 2 behavior).
    2. The arrow read has 3 outcomes: LEFT, RIGHT, or NO ARROW.
       NO ARROW = the Pi saw the marker in at least NoArrowMinPkts packets while
       creeping in and never reported an arrow. That marker is the last one:
       the robot finishes the approach to StopDistFt and stops (DONE).
    3. After TURN90 the robot does NOT stop. It goes back to SEARCH (looking
       straight ahead first), so it finds the next marker and repeats.
    4. While searching for the next marker, the search steps toward the side it 
       just turned to (SearchDir = arrow direction).
    5. Old-marker guard: right after the turn, the marker we just left is ~1 ft
       away beside us. Any detection within OldMarkerIgnoreDeg of the direction
       of that old marker is ignored, so the robot can't go back to it.
    6. The "last arrow seen" backup is cleared at every new marker.
    7. FAST mode (AlignOnlyFirst = true): the next marker is basically straight
       ahead after each turn, so after the FIRST marker there is no SEARCH and no
       ALIGN. After TURN90 the robot goes straight to LOOK, waits for a NEW
       distance from the Pi (the Pi's median keeps the old marker's distance until
       7 new frames come in), and drives straight. If the Pi doesn't see the next
       marker within NextLookTimeout, it falls back to SEARCH.
       Tune TurnDeg for the floor so the robot lands pointing at the next marker.

  ORDER:
    First marker: WAIT -> SEARCH -> STOP -> ALIGN -> LOOK -> DRIVE -> ARROW (creep + read)
                  -> APPROACH (to StopDistFt) -> TURN90
    Every next marker (AlignOnlyFirst = true):
                  TURN90 -> LOOK (new distance) -> DRIVE -> ARROW -> APPROACH -> TURN90 -> ...
    (AlignOnlyFirst = false: TURN90 -> SEARCH -> STOP -> ALIGN -> LOOK -> ... like the first one)
    Last marker (no arrow): ... -> ARROW -> APPROACH -> DONE

  State machine:
    WAIT     stand still for StartDelay
    SEARCH   look for SearchPause standing still; if nothing, turn SearchStepDeg
             toward SearchDir, stop, look again, repeat until the Pi reports a
             marker (that is not the old one)
    STOP     stop spinning, wait until still, then wait for a fresh packet
    ALIGN    turn by the angle the Pi reported, so the marker is straight ahead
    LOOK     stop, get a fresh packet, read the distance and any small leftover angle
    DRIVE    drive toward (distance - StopDistFt)
    ARROW    within ArrowStopFt: creep forward while reading the arrow
    APPROACH finish the drive to StopDistFt
    TURN90   turn TurnDeg toward the arrow, then go back to SEARCH
    DONE     motors off (only after the no-arrow marker)

  Serial log: same 12 tab-separated columns as Demo 1 / Demo 2 (state col 2 goes 0-9,
  same numbers as Demo 2). Lines starting with '#' are event messages.
*/

#include <Wire.h>
#define Arduino_Addr 0x08

// ---------------- Demo settings (set before download) ----------------
float StartDelay = 0.0;        // s before moving
float StopDistFt = 1.3;        // ft, where to stop at each marker (center of rotation to marker)
float FinalFinalStopFt = 1.0;   // FINALSTOP: ft, stop distance at the LAST marker (no arrow), closer than StopDistFt
float ArrowStopFt = 3.0;       // ft, SLOW DOWN here (center to marker) to read the arrow (no stop)
float ArrowCreepSpeed = 0.15;  // m/s speed request while reading the arrow
float CamOffsetM = 0.10;       // m the camera sits AHEAD of the wheel axle (MEASURE THIS)
float DistToM = 0.3048;        // Pi distance units -> m (0.3048 if feet)
float AngleSign = 1.0;         // +1 if Pi angle is + = left, -1 if + = right
float SearchStepDeg = 60.0;    // deg turned between looks while searching
float SearchPause = 0.03;      // s looking after each search step (laptop value)
float SearchDir = 1.0;         // +1 search stepping left (CCW), -1 right. FINAL: only for the
                               // FIRST marker; after that it follows the last arrow
float MaxMarkerFt = 5.0;       // MAXDIST: ft, ignore any marker the Pi reports farther than this
float CreepDistIn = 6.0;       // 6INCH: in, forward creep when the next marker isn't seen after a turn
float CreepSpeed = 0.15;       // 6INCH: m/s speed request while creeping (same as ArrowCreepSpeed)
float TurnDeg = 90.0;          // FINAL: deg turned at each arrow (98 on the laptop copy, makes a real 90)
float OldMarkerIgnoreDeg = 45.0;  // FINAL: ignore detections within this many deg of the marker we just left
int NoArrowMinPkts = 10;       // FINAL: marker packets with no arrow (and no arrow at all) = last marker
int GreenMinPkts = 2;          // FINAL: green readings needed to call LEFT
float ArrowMaxTime = 3.0;      // FINAL: s max in ARROW before deciding with what we have
bool AlignOnlyFirst = false;   // CHECKANGLE: false = SEARCH + ALIGN after every turn. FINAL FAST: true = after the first marker, skip SEARCH/ALIGN and
                               // drive straight ahead after each turn (tune TurnDeg)
float NextLookTimeout = 1.0;   // FINAL FAST: s to wait after a turn for a new distance before SEARCH
// -----------------------------------------------------------------------

// Inner loop P gains (unchanged from Demo 1). Speed error in, voltage out.
float Kp_rho_in = 37.8;
float Kp_phi_in = 6.55;

// Outer loop PI gains (unchanged from the final Demo 1 code).
// The integral (Ki) only runs within IntBand of the goal.
float Kp_phi_out = 6.0;
float Kd_phi_out = 0.0;
float Kp_rho_out = 6.0;
float Kd_rho_out = 0.0;
float Ki_phi_out = 2.5;
float Ki_rho_out = 0.5;
float IntBandPhi = 5.0 * PI / 180.0;
float IntBandRho = 0.05;

// Speed limits on what the outer loops can request (laptop values)
float phidot_max = 2.5;              // rad/s
float rhodot_max = 1.3;              // m/s request

// Phase end conditions
float AlignTol = 1.0 * PI / 180.0;   // rad, marker counted as centered
float Turn90Tol = 3.0 * PI / 180.0;  // rad
float DistTol = 0.0508;              // m (2 in)
float StillRate = 0.01;              // m/s and rad/s counted as "stopped"
float SettleTime = 0.03;             // s stopped before a phase counts as done
float StuckTime = 0.5;               // s stopped outside tolerance before moving on anyway
float PhaseTimeout = 10.0;           // s max for any single turn or drive phase
float LookTimeout = 0.5;             // s to wait for a fresh packet after stopping
float ArrowTimeout = 1.0;            // s of reading before green / no-arrow can be decided
int ArrowConfirm = 3;                // NOREDWINS: readings of one color needed to decide right away
                                     // (RedWins removed Nov 20: red and green are treated the same)
float ReAimDeg = 1.0;                // deg, leftover angle in LOOK bigger than this is corrected

// Extra voltage added in the direction of motion to overcome motor friction (same as Demo 1)
float FrictionVolts = 0.5;

// Robot geometry (final Demo 1 values)
float r = 0.075;             // wheel radius (m)
float d = 0.3289;            // distance between the wheels (m)

float BatteryVoltage = 7.8;  // V, full PWM duty cycle
const float FtToM = 0.3048;
const float DegToRad = PI / 180.0;

// Motor driver pins {direction, PWM}. Motor 1 = right wheel, Motor 2 = left wheel (mirrored)
int Motor1[2] = {7, 9};
int Motor2[2] = {8, 10};
int MotorEnable = 4;
bool FlipM1 = false;
bool FlipM2 = false;

// Encoder pins. Channel A is on an interrupt pin (2 or 3).
int M1EncA = 2;
int M1EncB = 5;
int M2EncA = 3;
int M2EncB = 6;

volatile long M1Pos = 0;
volatile long M2Pos = 0;
const float CountsPerRev = 3200.0;

// Control loop timing: 100 Hz
unsigned long desired_Ts = 10;   // ms
float dt = desired_Ts / 1000.0;
unsigned long last_time, start_time;

// State machine (same numbers as Demo 2: APPROACH = 8, DONE = 9)
enum State { WAIT, SEARCH, STOP, ALIGN, LOOK, DRIVE, ARROW, TURN90, APPROACH, DONE, CREEP };   // 6INCH: CREEP = 10
State state = WAIT;

// Controller memory between loops
float PrevTh1 = 0, PrevTh2 = 0;
float phi_des = 0, rho_des = 0;
float settle_timer = 0;
float phase_timer = 0;
float phi_int = 0;
bool search_looking = true;
float rho_int = 0;

// Marker info saved between states
float beacon_dist_m = 0;      // camera distance from the STOP reading (backup for LOOK)
int arrow_seen = 0;           // 0 = none, +1 = left, -1 = right (last arrow seen at THIS marker)
int turn_dir = 0;             // arrow decision at this marker: +1 left, -1 right, 0 = no arrow (last marker)
int arrow_left_n = 0;         // ARROW state: green readings so far
int arrow_right_n = 0;        // ARROW state: red readings so far
int arrow_det_n = 0;          // FINAL: ARROW state: packets with the marker detected
unsigned int arrow_pkt = 0;
unsigned int packet_mark = 0;
int markers_done = 0;         // FINAL: markers we have turned at so far
float old_marker_phi = 0;     // FINAL: heading (rad) that pointed at the marker we just left
bool look_after_turn = false; // FINAL FAST: LOOK came straight from TURN90 (no search/align)
int creep_tries = 0;          // 6INCH: creeps done since the last turn (log only, no limit)
bool first_look = false;      // CHECKANGLE: first SEARCH look after a turn (longer look)
float far_dist = -1;          // MAXDIST FIX: last Pi distance rejected as too far
float stop_dist_mark = 0;     // MAXDIST FIX: Pi distance when STOP settled (stale median)
float dist_mark = 0;          // FINAL FAST: Pi distance when the turn ended (old marker's median)

// ---------------- I2C from the Pi ----------------
// Byte 0: bit 0 = beacon detected, bit 1 = left arrow, bit 2 = right arrow
// Bytes 1-4: float distance, bytes 5-8: float angle
volatile bool beacon_detected = 0;
volatile bool arrow_direction = 0;   // 0 = left, 1 = right
volatile bool no_turn = 1;           // 1 = no arrow seen in this packet
volatile float distance_away = 0;
volatile float angle_away = 0;
volatile unsigned int packet_count = 0;

void CV_Info(int numBytes) {
  // smbus2 write_i2c_block_data sends a command byte first: drop it
  if (numBytes == 10) {
    Wire.read();
    numBytes = 9;
  }
  if (numBytes != 9) {
    while (Wire.available()) Wire.read();
    return;
  }

  byte beacon_info = Wire.read();
  beacon_detected = bitRead(beacon_info, 0);
  if (bitRead(beacon_info, 1) == 1) {
    arrow_direction = 0;
    no_turn = 0;
  } else if (bitRead(beacon_info, 2) == 1) {
    arrow_direction = 1;
    no_turn = 0;
  } else {
    no_turn = 1;
  }

  float dist_in, ang_in;
  uint8_t geo_values[8];
  for (int i = 0; i < 8; i++) geo_values[i] = Wire.read();
  memcpy(&dist_in, &geo_values[0], sizeof(float));
  memcpy(&ang_in, &geo_values[4], sizeof(float));
  distance_away = dist_in;
  angle_away = ang_in;
  packet_count++;
}

// Latest packet, copied out of the ISR variables every loop
bool b_det = 0, n_turn = 1, a_dir = 0;
float pi_dist = 0, pi_ang = 0;
unsigned int pkt = 0;

void enterState(State s) {
  state = s;
  settle_timer = 0;
  phase_timer = 0;
  phi_int = 0;
  rho_int = 0;
  Serial.print("# state ");
  Serial.println((int)s);
}

void startSearch(float phi_now) {
  phi_des = phi_now;
  search_looking = true;
  packet_mark = packet_count;
  enterState(SEARCH);
}

// FINAL: angle wrapped to -PI..PI
float wrapAngle(float a) {
  while (a > PI) a -= 2.0 * PI;
  while (a < -PI) a += 2.0 * PI;
  return a;
}

// FINAL: true if the marker in this packet is a NEW one (not the one we just left).
// Before the first turn every detection counts.
bool newMarkerSeen(float phi_now, bool check_dist) {
  if (!b_det) return false;
  // MAXDIST: too far away, ignore it. Only when the distance is a NEW median (check_dist)
  if (check_dist && pi_dist > MaxMarkerFt * FtToM / DistToM) {
    far_dist = pi_dist;      // remember it so SEARCH/CREEP don't keep stopping for it
    return false;
  }
  // MAXDIST FIX: same median the STOP check already called too far: still that far marker
  if (!check_dist && pi_dist == far_dist) return false;
  if (markers_done == 0) return true;
  float bearing = phi_now + AngleSign * pi_ang * DegToRad;
  if (abs(wrapAngle(bearing - old_marker_phi)) < OldMarkerIgnoreDeg * DegToRad) {
    return false;
  }
  return true;
}

void setup() {
  pinMode(MotorEnable, OUTPUT);
  pinMode(Motor1[0], OUTPUT);
  pinMode(Motor1[1], OUTPUT);
  pinMode(Motor2[0], OUTPUT);
  pinMode(Motor2[1], OUTPUT);

  pinMode(M1EncA, INPUT);
  pinMode(M1EncB, INPUT);
  pinMode(M2EncA, INPUT);
  pinMode(M2EncB, INPUT);
  attachInterrupt(digitalPinToInterrupt(M1EncA), M1EncISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2EncA), M2EncISR, CHANGE);

  Serial.begin(115200);
  Serial.println("t\tstate\tphi_des\tphi\trho_des\trho\tphi__d\tphi_dot\trho_dot_d\trho_dot\tVa1\tVa2");

  Wire.begin(Arduino_Addr);
  Wire.onReceive(CV_Info);

  digitalWrite(MotorEnable, HIGH);
  last_time = millis();
  start_time = last_time;
}

void loop() {
  if (state == DONE) return;

  noInterrupts();
  b_det = beacon_detected;
  n_turn = no_turn;
  a_dir = arrow_direction;
  pi_dist = distance_away;
  pi_ang = angle_away;
  pkt = packet_count;
  long M1Count = M1Pos;
  long M2Count = M2Pos;
  interrupts();

  // Remember the last arrow seen while heading to THIS marker (cleared at each new marker)
  if (b_det && !n_turn && state >= ALIGN && state <= APPROACH) arrow_seen = a_dir ? -1 : 1;

  float t = (float)(last_time - start_time) / 1000.0;

  float th1 = 2.0 * PI * (float)M1Count / CountsPerRev;
  float th2 = 2.0 * PI * (float)M2Count / CountsPerRev;
  float thdot1 = (th1 - PrevTh1) / dt;
  float thdot2 = (th2 - PrevTh2) / dt;
  PrevTh1 = th1;
  PrevTh2 = th2;

  float rho_dot = r * (thdot1 + thdot2) / 2.0;
  float phi_dot = r * (thdot1 - thdot2) / d;
  float rho = r * (th1 + th2) / 2.0;
  float phi = r * (th1 - th2) / d;

  bool still = abs(rho_dot) < StillRate && abs(phi_dot) < StillRate;
  if (still) settle_timer += dt; else settle_timer = 0;
  phase_timer += dt;

  bool fresh = (unsigned int)(pkt - packet_mark) >= 2;

  if (state != DRIVE && state != APPROACH && state != ARROW && state != CREEP) rho_des = rho;   // 6INCH: CREEP keeps its goal

  switch (state) {
    case WAIT:
      phi_des = phi;
      if (t >= StartDelay) {
        startSearch(phi);
      }
      break;

    case SEARCH:
      if (search_looking) {
        if (settle_timer < SettleTime) {
          packet_mark = pkt;
          phase_timer = 0;
        } else if (pkt != packet_mark && newMarkerSeen(phi, false)) {   // FINAL: ignores the old marker
          phi_des = phi;
          enterState(STOP);
        } else if (markers_done > 0 && phase_timer >= NextLookTimeout) {
          // 6INCH: after the first marker we NEVER spin search. Nothing straight ahead:
          // creep forward 6 in and look again, as many times as it takes.
          creep_tries++;
          rho_des = rho + CreepDistIn * 0.0254;
          phi_des = phi;
          packet_mark = pkt;
          Serial.print("# not seen, creep ");
          Serial.println(creep_tries);
          enterState(CREEP);
        } else if (phase_timer >= (first_look ? NextLookTimeout : SearchPause)) {
          first_look = false;   // CHECKANGLE: only the first look after a turn is long
          search_looking = false;
          phi_des = phi + SearchDir * SearchStepDeg * DegToRad;
          phase_timer = 0;
          packet_mark = pkt;
          Serial.println("# search step");
        }
      } else {
        if (pkt != packet_mark && newMarkerSeen(phi, false)) {          // FINAL: ignores the old marker
          phi_des = phi;
          Serial.println("# seen while turning");
          enterState(STOP);
          break;
        }
        if ((abs(phi_des - phi) < 5.0 * DegToRad && settle_timer >= SettleTime) ||
            phase_timer >= 3.0) {
          search_looking = true;
          phase_timer = 0;
          settle_timer = 0;
        }
      }
      break;

    case STOP:
      if (settle_timer < SettleTime) {
        packet_mark = pkt;
        phase_timer = 0;
        stop_dist_mark = pi_dist;   // MAXDIST FIX: wait for a distance newer than this
      } else if ((fresh && (pi_dist != stop_dist_mark || !b_det)) ||
                 (b_det && phase_timer > ((markers_done > 0) ? NextLookTimeout : LookTimeout))) {
        // CHECKANGLE / MAXDIST FIX: use a NEW median (fresh angle and distance). If none came
        // before the timeout but the marker is still in view, use it without the 5 ft check.
        bool new_median = (pi_dist != stop_dist_mark);
        if (!new_median) Serial.println("# no new distance, using marker anyway");
        if (newMarkerSeen(phi, new_median)) {
          beacon_dist_m = pi_dist * DistToM;
          phi_des = phi + AngleSign * pi_ang * DegToRad;
          arrow_seen = 0;                 // FINAL: new marker, forget the old arrow
          Serial.print("# marker ");
          Serial.print(markers_done + 1);
          Serial.print(" at deg ");
          Serial.print(AngleSign * pi_ang, 2);
          Serial.print(" dist m ");
          Serial.println(beacon_dist_m, 3);
          enterState(ALIGN);
        } else {
          startSearch(phi);
        }
      } else if (phase_timer > ((markers_done > 0) ? NextLookTimeout : LookTimeout)) {
        startSearch(phi);   // CHECKANGLE: after a turn, give the Pi NextLookTimeout for a new median
      }
      break;

    case ALIGN:
      if ((abs(phi_des - phi) < AlignTol && settle_timer >= SettleTime) ||
          settle_timer >= StuckTime || phase_timer >= PhaseTimeout) {
        packet_mark = pkt;
        enterState(LOOK);
      }
      break;

    case LOOK: {
      if (look_after_turn) {
        // FINAL FAST: no align. Wait until the Pi reports the next marker with a NEW
        // distance (a new median, not the old marker's), then drive straight.
        if (settle_timer < SettleTime) {
          phase_timer = 0;
          break;
        }
        bool got_next = fresh && newMarkerSeen(phi, true) && pi_dist != dist_mark;
        if (!got_next) {
          if (phase_timer > NextLookTimeout) {
            Serial.println("# next marker not seen, searching");
            look_after_turn = false;
            startSearch(phi);
          }
          break;
        }
        look_after_turn = false;
        arrow_seen = 0;
        float go = pi_dist * DistToM + CamOffsetM - StopDistFt * FtToM;
        if (go < 0) go = 0;
        Serial.print("# marker ");
        Serial.print(markers_done + 1);
        Serial.print(" straight ahead, drive m ");
        Serial.println(go, 3);
        enterState(DRIVE);
        rho_des = rho + go;
        break;
      }
      bool got = fresh && b_det;
      if (got || phase_timer > LookTimeout) {
        float cam_dist = got ? pi_dist * DistToM : beacon_dist_m;
        if (got && abs(pi_ang) > ReAimDeg) phi_des = phi + AngleSign * pi_ang * DegToRad;
        float go = cam_dist + CamOffsetM - StopDistFt * FtToM;
        if (go < 0) go = 0;
        Serial.print("# drive m ");
        Serial.println(go, 3);
        enterState(DRIVE);
        rho_des = rho + go;
      }
      break;
    }

    case DRIVE:
      // FINAL: every marker: once within ArrowStopFt, creep and read the arrow
      if ((rho_des - rho) <= (ArrowStopFt - StopDistFt) * FtToM) {
        arrow_left_n = 0;
        arrow_right_n = 0;
        arrow_det_n = 0;
        arrow_pkt = pkt;
        Serial.println("# slowing to read arrow");
        enterState(ARROW);
        break;
      }
      if ((abs(rho_des - rho) < DistTol && settle_timer >= SettleTime) ||
          settle_timer >= StuckTime || phase_timer >= PhaseTimeout) {
        rho_des = rho;
        arrow_left_n = 0;
        arrow_right_n = 0;
        arrow_det_n = 0;
        arrow_pkt = pkt;
        enterState(ARROW);
      }
      break;

    case ARROW: {
      // FINAL: three outcomes. dir +1 = LEFT, -1 = RIGHT, 0 = NO ARROW (last marker)
      bool decided = false;
      int dir = 0;
      if (pkt != arrow_pkt) {
        arrow_pkt = pkt;
        if (b_det) {
          arrow_det_n++;
          if (!n_turn) {
            if (a_dir) arrow_right_n++; else arrow_left_n++;
          }
        }
        Serial.print("# arrow pkt det=");
        Serial.print(arrow_det_n);
        Serial.print(" left=");
        Serial.print(arrow_left_n);
        Serial.print(" right=");
        Serial.println(arrow_right_n);
      }

      // NOREDWINS: red and green are treated the same. ArrowConfirm of one color
      // decides right away; otherwise after ArrowTimeout the color with more readings wins.
      if (arrow_right_n >= ArrowConfirm) {
        dir = -1; decided = true;                       // red
      } else if (arrow_left_n >= ArrowConfirm) {
        dir = 1; decided = true;                        // green
      } else if (phase_timer > ArrowTimeout) {
        if (arrow_right_n > arrow_left_n) {
          dir = -1; decided = true;                     // more red
        } else if (arrow_left_n > arrow_right_n && arrow_left_n >= GreenMinPkts) {
          dir = 1; decided = true;                      // more green
        } else if (arrow_left_n == 0 && arrow_right_n == 0 && arrow_det_n >= NoArrowMinPkts) {
          dir = 0; decided = true;                      // marker clearly seen, never an arrow
        } else if (phase_timer > ArrowMaxTime) {
          // Not enough clean readings: use what we have
          if (arrow_left_n > arrow_right_n) dir = 1;
          else if (arrow_right_n > arrow_left_n) dir = -1;
          else dir = arrow_seen;                        // 0 if no arrow was ever seen here
          decided = true;
          Serial.println("# arrow max time");
        }
      }

      if (decided) {
        turn_dir = dir;
        if (dir == 0) {
          // FINALSTOP: last marker, so drive in closer: FinalFinalStopFt instead of StopDistFt
          rho_des += (StopDistFt - FinalFinalStopFt) * FtToM;
        }
        Serial.print("# arrow ");
        if (dir > 0) Serial.println("LEFT");
        else if (dir < 0) Serial.println("RIGHT");
        else Serial.println("NONE -> last marker");
        Serial.print("# approach m ");
        Serial.println(rho_des - rho, 3);
        enterState(APPROACH);
      }
      break;
    }

    case APPROACH:
      if ((abs(rho_des - rho) < DistTol && settle_timer >= SettleTime) ||
          settle_timer >= StuckTime || phase_timer >= PhaseTimeout) {
        rho_des = rho;
        if (turn_dir == 0) {
          // FINAL: marker with no arrow = end of the course
          Serial.println("# last marker reached");
          enterState(DONE);
        } else {
          old_marker_phi = phi;            // FINAL: we are facing the marker we are about to leave
          phi_des = phi + turn_dir * TurnDeg * DegToRad;
          enterState(TURN90);
        }
      }
      break;

    case TURN90:
      if ((abs(phi_des - phi) < Turn90Tol && settle_timer >= SettleTime) ||
          settle_timer >= StuckTime || phase_timer >= PhaseTimeout) {
        // FINAL: don't stop. Go for the next marker.
        markers_done++;
        SearchDir = (turn_dir > 0) ? 1.0 : -1.0;   // if we do have to search, step toward the turn side
        Serial.print("# turned at marker ");
        Serial.println(markers_done);
        if (AlignOnlyFirst) {
          // FAST: next marker should be straight ahead. Hold this heading and get its distance.
          phi_des = phi;
          dist_mark = pi_dist;
          packet_mark = pkt;
          look_after_turn = true;
          enterState(LOOK);
        } else {
          dist_mark = pi_dist;   // CHECKANGLE: old marker's distance, so STOP waits for a new one
          first_look = true;     // CHECKANGLE: next marker should be in frame, give it time
          creep_tries = 0;       // 6INCH: new leg, restart the creep count (for the log)
          startSearch(phi);
        }
      }
      break;

    case CREEP:
      // 6INCH: slow 6 in forward, heading held. Stop early if the marker shows up.
      if (pkt != packet_mark && newMarkerSeen(phi, false)) {
        rho_des = rho;
        phi_des = phi;
        Serial.println("# seen while creeping");
        enterState(STOP);
        break;
      }
      if ((abs(rho_des - rho) < DistTol && settle_timer >= SettleTime) ||
          settle_timer >= StuckTime || phase_timer >= PhaseTimeout) {
        rho_des = rho;
        first_look = true;     // another long look straight ahead
        startSearch(phi);
      }
      break;

    default:
      break;
  }

  if (state == DONE) {
    driveMotors(0, 0);
    Serial.println("END");
    return;
  }

  // Outer PI(D) loops, same as Demo 1
  float phi_dot_d = 0, rho_dot_d = 0;
  if (state != WAIT) {
    float e_phi = phi_des - phi;
    float e_rho = rho_des - rho;

    if (state != SEARCH && abs(e_phi) < IntBandPhi) {
      phi_int += e_phi * dt;
    } else {
      phi_int = 0;
    }
    if ((state == DRIVE || state == APPROACH || state == ARROW || state == CREEP) && abs(e_rho) < IntBandRho) {
      rho_int += e_rho * dt;
    } else {
      rho_int = 0;
    }

    phi_dot_d = Kp_phi_out * e_phi + Ki_phi_out * phi_int - Kd_phi_out * phi_dot;
    rho_dot_d = Kp_rho_out * e_rho + Ki_rho_out * rho_int - Kd_rho_out * rho_dot;

    if (abs(phi_dot_d) > phidot_max) {
      phi_int -= e_phi * dt;
      phi_dot_d = constrain(phi_dot_d, -phidot_max, phidot_max);
    }
    float rho_lim = (state == ARROW) ? ArrowCreepSpeed : ((state == CREEP) ? CreepSpeed : rhodot_max);   // 6INCH
    if (abs(rho_dot_d) > rho_lim) {
      rho_int -= e_rho * dt;
      rho_dot_d = constrain(rho_dot_d, -rho_lim, rho_lim);
    }
  }

  // Inner P loops, same as Demo 1
  float Va_bar = Kp_rho_in * (rho_dot_d - rho_dot);
  float dVa = Kp_phi_in * (phi_dot_d - phi_dot);
  float Va1 = (Va_bar + dVa) / 2.0;
  float Va2 = (Va_bar - dVa) / 2.0;

  if (FrictionVolts > 0) {
    if (abs(Va1) > 0.3) Va1 += (Va1 > 0) ? FrictionVolts : -FrictionVolts;
    if (abs(Va2) > 0.3) Va2 += (Va2 > 0) ? FrictionVolts : -FrictionVolts;
  }

  float biggest = max(abs(Va1), abs(Va2));
  if (biggest > BatteryVoltage) {
    Va1 *= BatteryVoltage / biggest;
    Va2 *= BatteryVoltage / biggest;
  }
  if (state == WAIT) {
    Va1 = 0;
    Va2 = 0;
  }
  driveMotors(Va1, Va2);

  // 12-column log, same format as Demo 1 (115200 baud)
  Serial.print(t, 3);                       Serial.print("\t");
  Serial.print((int)state);                 Serial.print("\t");
  Serial.print(phi_des * 180.0 / PI, 2);    Serial.print("\t");
  Serial.print(phi * 180.0 / PI, 2);        Serial.print("\t");
  Serial.print(rho_des / FtToM, 3);         Serial.print("\t");
  Serial.print(rho / FtToM, 3);             Serial.print("\t");
  Serial.print(phi_dot_d, 3);               Serial.print("\t");
  Serial.print(phi_dot, 3);                 Serial.print("\t");
  Serial.print(rho_dot_d, 3);               Serial.print("\t");
  Serial.print(rho_dot, 3);                 Serial.print("\t");
  Serial.print(Va1, 2);                     Serial.print("\t");
  Serial.println(Va2, 2);

  while (millis() < last_time + desired_Ts) {
  }
  last_time = millis();
}

void driveMotors(float M1Voltage, float M2Voltage) {
  digitalWrite(Motor1[0], ((M1Voltage > 0) != FlipM1) ? HIGH : LOW);
  int M1PWM = (int)(255.0 * abs(M1Voltage) / BatteryVoltage);
  analogWrite(Motor1[1], min(M1PWM, 255));

  digitalWrite(Motor2[0], ((M2Voltage > 0) != FlipM2) ? LOW : HIGH);
  int M2PWM = (int)(255.0 * abs(M2Voltage) / BatteryVoltage);
  analogWrite(Motor2[1], min(M2PWM, 255));
}

void M1EncISR() {
  if (digitalRead(M1EncA) == digitalRead(M1EncB)) {
    M1Pos += 2;
  } else {
    M1Pos -= 2;
  }
}

void M2EncISR() {
  if (digitalRead(M2EncA) == digitalRead(M2EncB)) {
    M2Pos -= 2;
  } else {
    M2Pos += 2;
  }
}
