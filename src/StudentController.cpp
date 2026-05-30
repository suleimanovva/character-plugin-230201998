// Arkheon Simulation Technologies
// Proprietary and Confidential.
#define _CRT_SECURE_NO_WARNINGS
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <windows.h>

#include "SimCharAnimCustomModelPlugin.h"
#include <model/AnimationModel.h>
#include <model/IModel.h>
#include <model/ModelFactoryRegistry.h>
#include <plugin/IModelPluginService.h>
#include <plugin/IPluginServices.h>
#include <plugin/PluginContext.h>

namespace arkheon::sample::simcharanimcustommodel {
namespace {

enum JointIdx {
  J_HIPS = 0,
  J_SPINE,
  J_CHEST,
  J_L_UPLEG,
  J_R_UPLEG,
  J_L_LEG,
  J_R_LEG,
  J_L_FOOT,
  J_R_FOOT,
  J_L_ARM,
  J_R_ARM,
  J_L_FOREARM,
  J_R_FOREARM,
  JOINT_COUNT_USED
};
enum MotionState {
  STATE_RUNNING = 0,
  STATE_JUMP = 1,
  STATE_SLIDING = 2,
  STATE_LANDING = 3,
  STATE_STAND = 4,
  STATE_ANTIGRAVITY = 5,
  STATE_SALTO = 6,
  STATE_BENT_JUMP = 7,
  STATE_SWISH = 8,
  STATE_FLOSS = 9,
  STATE_COUNT = 10
};

struct JointRot {
  float rx, ry, rz;
};

// Math Utils
static inline float lerp(float a, float b, float t) { return a + (b - a) * t; }
static inline float smoothstep(float t) {
  return t <= 0.f ? 0.f : (t >= 1.f ? 1.f : t * t * (3.f - 2.f * t));
}
static void zero_pose(JointRot pose[JOINT_COUNT_USED]) {
  for (int i = 0; i < JOINT_COUNT_USED; ++i)
    pose[i] = {0.0f, 0.0f, 0.0f};
}

// ── 20-FRAME STOP MOTION PARKOUR VAULT ────────────────────────────────
//
// AXIS CONVENTIONS (standard skeleton, matches engine joint overrides):
//   rx = Pitch  (forward/back tilt  — hip flexion, knee flexion, ankle
//   dorsiflexion) ry = Yaw    (left/right turn    — leg abduction/adduction) rz
//   = Roll   (twist around bone  — internal/external rotation)
//
// SIGN CONVENTIONS (right-hand rule, looking from positive axis toward origin):
//   Hip rx:    positive = hip flexion (leg forward/up)
//              negative = hip extension (leg back)
//   Knee rx:   positive = knee flexion (shin toward thigh)
//              always >= 0 anatomically
//   Ankle rx:  positive = plantarflexion (foot points down)
//              negative = dorsiflexion  (foot pulls up)
//   Spine rx:  positive = trunk forward lean
//   Arm rx:    positive = shoulder flexion (arm forward/up)
//              negative = shoulder extension (arm back)
//   Forearm rx: positive = elbow flexion (fist toward shoulder)
//
// LEG PHASING:
//   Frames 1-6  (approach run): legs are in running gait, phase-offset by ~180
//   deg. Frames 7-13 (vault over wall): both legs drive together (symmetrical
//   tuck/push). Frames 14-20 (landing): both legs absorb impact together, then
//   rise.
//
// ARM PHASING:
//   Frames 1-6  (approach): counter-swing to legs (left arm forward = right leg
//   forward). Frames 7-10 (wall contact / push): both arms reach/push forward.
//   Frames 11-20 (flight / landing): arms spread for balance, then relax.
//
// ANKLE COMPENSATION:
//   Ankle rx is set to roughly cancel knee flexion so the sole stays flat on
//   ground:
//     ankle_rx ≈ -(knee_rx * 0.6)   (approximate neutral foot stance)
//   During flight (frames 7-13) foot can point freely (plantarflexion for
//   aesthetics).
//
// SPINE / CHEST:
//   spine_rx mirrors trunk lean — forward during run approach and vault push.
//   chest_rx adds a secondary follow-through curve (≈ 50% of spine angle,
//   lagging).
// ──────────────────────────────────────────────────────────────────────

struct LegAngles {
  float hip_rx, hip_ry, knee_rx, ankle_rx;
};
struct ArmAngles {
  float shoulder_rx, shoulder_rz, elbow_rx;
};
struct TrunkAngles {
  float spine_rx, chest_rx;
};

static void pose_frame(JointRot out[JOINT_COUNT_USED], int frame) {
  zero_pose(out);

  LegAngles L = {}, R = {};   // left/right leg
  ArmAngles LA = {}, RA = {}; // left/right arm
  TrunkAngles trunk = {};

  // ── Per-frame pose data ─────────────────────────────────────────────
  // Running approach (frames 1-6): alternating gait.
  // Vault (frames 7-13): symmetrical, both legs together.
  // Landing (frames 14-20): both legs together, impact absorption.

  switch (frame) {
  // ── APPROACH RUN ────────────────────────────────────────────────
  case 1: /* Standing / run cycle start */
    L = {20, 0, 10, -6};
    R = {-20, 0, 5, -3};
    LA = {20, -20, 30};
    RA = {-20, 20, 10};
    trunk = {10, 5};
    break;
  case 2: /* Run mid-swing L */
    L = {40, 0, 25, -15};
    R = {-15, 0, 5, -3};
    LA = {-15, -20, 10};
    RA = {25, 20, 40};
    trunk = {12, 6};
    break;
  case 3: /* Run contact R */
    L = {55, 0, 35, -21};
    R = {-5, 0, 15, -9};
    LA = {-25, -20, 5};
    RA = {35, 20, 50};
    trunk = {15, 8};
    break;
  case 4: /* Pre-takeoff squat */
    L = {10, 0, 40, -24};
    R = {30, 0, 70, -42};
    LA = {5, -25, 20};
    RA = {10, 25, 30};
    trunk = {20, 10};
    break;
  case 5: /* Springing up — full extension */
    L = {-10, 0, 5, -3};
    R = {-15, 0, 0, 0};
    LA = {30, -25, 25};
    RA = {35, 25, 35};
    trunk = {5, 2};
    break;
  case 6: /* Launch — both feet leave ground */
    L = {-15, 0, 0, 5};
    R = {-10, 0, 0, 5};
    LA = {50, -30, 15};
    RA = {55, 30, 20}; // arms reach up/forward toward wall
    trunk = {-5, -2};
    break;

  // ── VAULT OVER WALL ─────────────────────────────────────────────
  case 7: /* Ascending — knees tuck up */
    L = {60, -5, 70, 20};
    R = {65, 5, 75, 22};
    LA = {60, -35, 60};
    RA = {60, 35, 60}; // arms on wall
    trunk = {10, 5};
    break;
  case 8: /* Apex — maximum tuck, hips over wall */
    L = {100, -8, 100, 30};
    R = {105, 8, 105, 32};
    LA = {50, -35, 80};
    RA = {50, 35, 80}; // elbows bent, pushing
    trunk = {15, 8};
    break;
  case 9: /* Tuck over wall — hips clearing */
    L = {110, -10, 120, 36};
    R = {115, 10, 125, 38};
    LA = {30, -30, 90};
    RA = {30, 30, 90}; // elbows deeply bent, push-off
    trunk = {20, 12};
    break;
  case 10: /* Push off wall — legs kicking over */
    L = {90, -8, 120, 36};
    R = {95, 8, 125, 38};
    LA = {-10, -25, 70};
    RA = {-10, 25, 70}; // arms extending off wall
    trunk = {25, 15};
    break;
  case 11: /* Legs swinging over — extension begins */
    L = {60, -5, 60, 18};
    R = {65, 5, 65, 20};
    LA = {-20, -20, 30};
    RA = {-20, 20, 30}; // arms spread for balance
    trunk = {10, 8};
    break;
  case 12: /* Full extension — body horizontal */
    L = {20, 0, 5, 2};
    R = {20, 0, 5, 2};
    LA = {-10, -20, 10};
    RA = {-10, 20, 10};
    trunk = {5, 3};
    break;
  case 13: /* Dropping legs toward ground */
    L = {0, 0, 0, 5};
    R = {0, 0, 0, 5};
    LA = {5, -20, 15};
    RA = {5, 20, 15};
    trunk = {0, 0};
    break;

  // ── LANDING ─────────────────────────────────────────────────────
  case 14: /* Legs dropped, ground approach */
    L = {-15, 0, 10, -6};
    R = {-15, 0, 10, -6};
    LA = {15, -25, 20};
    RA = {15, 25, 20};
    trunk = {-5, -2};
    break;
  case 15: /* Touchdown — ball of foot contact */
    L = {5, 0, 20, -12};
    R = {5, 0, 20, -12};
    LA = {20, -30, 25};
    RA = {20, 30, 25};
    trunk = {5, 2};
    break;
  case 16: /* Impact squat — knee and hip flex absorb */
    L = {25, 0, 50, -30};
    R = {25, 0, 50, -30};
    LA = {15, -30, 30};
    RA = {15, 30, 30};
    trunk = {20, 10};
    break;
  case 17: /* Deep squat — maximum absorption */
    L = {45, 0, 95, -57};
    R = {45, 0, 95, -57};
    LA = {10, -30, 25};
    RA = {10, 30, 25};
    trunk = {30, 18};
    break;
  case 18: /* Rising — unloading */
    L = {35, 0, 70, -42};
    R = {35, 0, 70, -42};
    LA = {5, -25, 15};
    RA = {5, 25, 15};
    trunk = {20, 12};
    break;
  case 19: /* Nearly upright */
    L = {10, 0, 25, -15};
    R = {10, 0, 25, -15};
    LA = {5, -20, 10};
    RA = {5, 20, 10};
    trunk = {8, 4};
    break;
  case 20: /* Standing — cycle complete */
    L = {0, 0, 0, 0};
    R = {0, 0, 0, 0};
    LA = {0, -20, 5};
    RA = {0, 20, 5}; // arms rest slightly away from body
    trunk = {0, 0};
    break;

  default:
    break;
  }

  // ── Assign to output joints ─────────────────────────────────────────

  // Hips (upper legs)
  out[J_L_UPLEG].rx = L.hip_rx;
  out[J_L_UPLEG].ry = L.hip_ry;
  out[J_R_UPLEG].rx = R.hip_rx;
  out[J_R_UPLEG].ry = R.hip_ry;

  // Knees — rx only, anatomically constrained >= 0
  out[J_L_LEG].rx = (std::max)(0.0f, L.knee_rx);
  out[J_R_LEG].rx = (std::max)(0.0f, R.knee_rx);

  // Ankles — rx for dorsi/plantarflexion to keep foot flat on ground
  out[J_L_FOOT].rx = L.ankle_rx;
  out[J_R_FOOT].rx = R.ankle_rx;

  // Spine and chest — trunk lean
  out[J_SPINE].rx = trunk.spine_rx;
  out[J_CHEST].rx = trunk.chest_rx;

  // Shoulders
  out[J_L_ARM].rx = LA.shoulder_rx;
  out[J_L_ARM].rz =
      LA.shoulder_rz; // abduction (negative = away from body for left)
  out[J_R_ARM].rx = RA.shoulder_rx;
  out[J_R_ARM].rz =
      RA.shoulder_rz; // abduction (positive = away from body for right)

  // Elbows
  out[J_L_FOREARM].rx = (std::max)(0.0f, LA.elbow_rx); // flexion only
  out[J_R_FOREARM].rx = (std::max)(0.0f, RA.elbow_rx);
}

// ──────────────────────────────────────────────────────────────────────

static void blend_poses(JointRot result[JOINT_COUNT_USED],
                        const JointRot a[JOINT_COUNT_USED],
                        const JointRot b[JOINT_COUNT_USED], float t) {
  for (int i = 0; i < JOINT_COUNT_USED; ++i) {
    result[i].rx = lerp(a[i].rx, b[i].rx, t);
    result[i].ry = lerp(a[i].ry, b[i].ry, t);
    result[i].rz = lerp(a[i].rz, b[i].rz, t);
  }
}

class CustomAnimationModel final : public arkheon::astsim::IModel,
                                   public arkheon::astsim::IAnimationModel {
private:
  MotionState current_state_ = STATE_STAND;
  MotionState prev_state_ = STATE_STAND;

  double state_start_time_ = 0.0;
  float blend_t_ = 1.0f;
  bool transitioning_ = false;

  // Snapshot of the blended pose at the moment a new transition is triggered.
  // This avoids the pop artifact when keys are pressed mid-transition, because
  // we interpolate FROM the actual current visual state rather than from the
  // raw source keyframe.
  JointRot snapshot_pose_[JOINT_COUNT_USED] = {};

  // Per-key edge-detection state (press, not hold).
  bool key_held_[20] = {};
  MotionState pending_state_ =
      STATE_STAND; // set by tick() / pollInput(), consumed by evaluate()
  bool has_pending_state_ = false;

  // Natural resting stand pose with breathing and shifting weights
  void pose_stand(JointRot out[JOINT_COUNT_USED], float t) {
    zero_pose(out);

    // Breathing (1.2 rad/s)
    float breathe = std::sin(t * 1.2f) * 2.0f;

    // Микро-движения для состояния Stand (Key 1)
    // Вес переносится с частотой 0.7 Гц
    float sway = std::sin(t * 0.7f) * 2.0f; 

    // Бедра: немного наклоняем, когда он переносит вес
    out[J_L_UPLEG].rz = sway * 0.5f; 
    out[J_R_UPLEG].rz = sway * 0.5f;

    // Колени: одно слегка сгибается, другое распрямляется
    out[J_L_LEG].rz = -sway * 0.2f; 
    out[J_R_LEG].rz = sway * 0.2f;

    // Ступни: для устойчивости
    out[J_L_FOOT].rz = -sway * 0.1f;
    out[J_R_FOOT].rz = sway * 0.1f;

    // Spine & Chest - Gentle chest expansion
    out[J_SPINE].rx = 2.0f + breathe * 0.5f;
    out[J_CHEST].rx = 2.0f + breathe * 0.5f;

    // Arms (Shoulders) - Left: {0.0, 1.5, -0.20} rad, Right: {0.0, 1.5, 0.20}
    // rad
    out[J_L_ARM].rx = 0.0f;
    out[J_L_ARM].ry = 85.94f + breathe * 1.5f; // Drop left arm down
    out[J_L_ARM].rz = -11.46f;                 // -0.20 rad flare away from hips

    out[J_R_ARM].rx = 0.0f;
    out[J_R_ARM].ry = 85.94f + breathe * 1.5f; // Drop right arm down
    out[J_R_ARM].rz = 11.46f;                  // 0.20 rad flare away from hips

    // Elbows - Relaxed bend, slightly out of phase with each other
    out[J_L_FOREARM].rx = 10.0f + std::sin(t * 1.2f + 0.5f) * 2.0f;
    out[J_R_FOREARM].rx = 10.0f + std::sin(t * 1.2f - 0.5f) * 2.0f;
  }

  // Continuous procedural run cycle
  void pose_run(JointRot out[JOINT_COUNT_USED], float t) {
    zero_pose(out);

    // Run cycle frequencies and amplitudes (converted to degrees)
    float stride = std::sin(t * 8.3f) * 50.0f;  // Hip swing (Z-axis)
    float bodySway = std::sin(t * 8.3f) * 4.5f; // Torso twist/sway

    // 1. Hips (Leg Stride) - Z-axis (rz) swings forward/back
    out[J_L_UPLEG].rx = bodySway;
    out[J_L_UPLEG].rz = stride;

    out[J_R_UPLEG].rx = bodySway;
    out[J_R_UPLEG].rz = -stride; // Opposite leg

    // 2. Knees - Z-axis (rz) controls the bend.
    // We dynamically bend the knee only when the leg is cycling forward.
    out[J_L_LEG].rz = (stride > 0.0f) ? -std::abs(stride) * 0.75f : 0.0f;
    out[J_R_LEG].rz = (stride < 0.0f) ? -std::abs(stride) * 0.75f : 0.0f;

    // 3. Ankles - Z-axis (rz) keeps the foot dynamic during the stride
    out[J_L_FOOT].rz = std::abs(stride) * 0.25f;
    out[J_R_FOOT].rz = std::abs(stride) * 0.25f;

    // 4. Arms (Shoulders) - Исправленный мах
    float armSwing = stride * 0.5f; 

    // Используем ry для маха вперед-назад (отведение от корпуса)
    // 86.0f — это ваш базовый угол "вниз", armSwing добавляет колебание
    
    // Левая рука
    out[J_L_ARM].rx = 0.0f;
    out[J_L_ARM].ry = 86.0f - armSwing; // Мах вперед-назад
    out[J_L_ARM].rz = 0.0f;

    // Правая рука
    out[J_R_ARM].rx = 0.0f;
    out[J_R_ARM].ry = 86.0f + armSwing; // Противофаза
    out[J_R_ARM].rz = 0.0f;

    // 5. Elbows - Static athletic bend
    out[J_L_FOREARM].rx = 30.0f;
    out[J_L_FOREARM].ry = 0.0f;
    out[J_L_FOREARM].rz = 0.0f;
    
    out[J_R_FOREARM].rx = 30.0f;
    out[J_R_FOREARM].ry = 0.0f;
    out[J_R_FOREARM].rz = 0.0f;

    // 6. Spine/Chest - Lean forward into the sprint
    out[J_SPINE].rx = 15.0f;
    out[J_CHEST].rx = 10.0f;
  }

  // Procedural jump pose (anticipation, takeoff, landing)
  void pose_jump(JointRot out[JOINT_COUNT_USED], float t, float startTime) {
    zero_pose(out);
    
    // 1. БЕДРА (Точная копия друга: 1.0 и -1.0 радиан)
    // Разводим ноги для широкой стойки
    out[J_L_UPLEG].rz = 57.3f;
    out[J_R_UPLEG].rz = -57.3f; 

    // 2. КОЛЕНИ (Точная копия друга: -0.65 и -0.65 радиан)
    // Глубокий присед
    out[J_L_LEG].rz = -37.2f;
    out[J_R_LEG].rz = -37.2f;

    // 3. РУКИ (Исправленная копия друга)
    // Друг использовал 1.25 рад (71.6 град). Правой руке даем плюс, чтобы она не торчала вверх!
    out[J_L_ARM].rx = 5.7f; 
    out[J_L_ARM].ry = 71.6f;
    out[J_L_ARM].rz = 0.0f;
    
    out[J_R_ARM].rx = 5.7f; 
    out[J_R_ARM].ry = 71.6f; // ПЛЮС, чтобы рука была внизу
    out[J_R_ARM].rz = 0.0f;

    // 4. ЛОКТИ (Точная копия друга: {0.0, 0.20, -0.10} радиан)
    out[J_L_FOREARM].rx = 0.0f;
    out[J_L_FOREARM].ry = 11.5f;
    out[J_L_FOREARM].rz = -5.7f;
    
    out[J_R_FOREARM].rx = 0.0f;
    out[J_R_FOREARM].ry = 11.5f;
    out[J_R_FOREARM].rz = -5.7f;
  }

  void pose_state4(JointRot out[JOINT_COUNT_USED], float t) {
    zero_pose(out);

    // 1. НОГИ: Идеальный шпагат
    // Разводим бедра на 90 градусов в противоположные стороны
    out[J_L_UPLEG].rz = 90.0f;
    out[J_R_UPLEG].rz = -90.0f;

    // Колени абсолютно прямые (вытянутые носки)
    out[J_L_LEG].rz = 0.0f;
    out[J_R_LEG].rz = 0.0f;

    // 2. РУКИ: Строго наверх
    // 0.0f - это Т-поза (в стороны). 78.0f - это вниз. 
    // Значит, -90.0f поднимет руки строго вверх!
    out[J_L_ARM].rx = 0.0f;
    out[J_L_ARM].ry = -90.0f; 
    out[J_L_ARM].rz = 0.0f;
    
    out[J_R_ARM].rx = 0.0f;
    out[J_R_ARM].ry = -90.0f; 
    out[J_R_ARM].rz = 0.0f;

    // 3. ЛОКТИ: Абсолютно прямые
    out[J_L_FOREARM].rx = 0.0f;
    out[J_L_FOREARM].ry = 0.0f;
    out[J_L_FOREARM].rz = 0.0f;
    
    out[J_R_FOREARM].rx = 0.0f;
    out[J_R_FOREARM].ry = 0.0f;
    out[J_R_FOREARM].rz = 0.0f;

    // 4. СПИНА: Прямая осанка
    out[J_SPINE].rx = 0.0f;
  }

  // Procedural weightless freefall pose
  void pose_antigravity(JointRot out[JOINT_COUNT_USED], float t) {
    zero_pose(out);

    // 1. Shoulders: Float up and away from body (Roll / abduction)
    out[J_L_ARM].rx = std::sin(t * 0.8f) * 10.0f;
    out[J_L_ARM].ry = 20.0f + std::cos(t * 0.6f) * 5.0f;
    out[J_L_ARM].rz =
        -45.0f + std::sin(t * 0.5f) * 8.0f; // negative lifts arm outwards

    out[J_R_ARM].rx = std::cos(t * 0.8f + 0.3f) * 10.0f;
    out[J_R_ARM].ry = -20.0f - std::sin(t * 0.6f + 0.3f) * 5.0f;
    out[J_R_ARM].rz =
        45.0f + std::cos(t * 0.5f + 0.3f) * 8.0f; // positive lifts arm outwards

    // 2. Elbows: Relaxed float
    out[J_L_FOREARM].rx = 25.0f + std::sin(t * 0.9f) * 5.0f;
    out[J_R_FOREARM].rx = 25.0f + std::cos(t * 0.9f) * 5.0f;

    // 3. Spine/Chest: Backward arch for buoyancy look
    out[J_SPINE].rx = -8.0f + std::sin(t * 0.4f) * 3.0f;
    out[J_CHEST].rx = -5.0f + std::cos(t * 0.4f) * 3.0f;

    // 4. Hips: Slight asymmetrical tuck
    out[J_L_UPLEG].rx = 20.0f + std::sin(t * 0.4f) * 4.0f;
    out[J_R_UPLEG].rx = 18.0f + std::cos(t * 0.4f) * 4.0f;

    // 5. Knees: Loose zero-G bend
    out[J_L_LEG].rx = 25.0f + std::sin(t * 0.5f) * 5.0f;
    out[J_R_LEG].rx = 25.0f + std::cos(t * 0.5f) * 5.0f;

    // 6. Ankles: Loose plantarflexion pointing toes down
    out[J_L_FOOT].rx = 15.0f + std::sin(t * 0.3f) * 4.0f;
    out[J_R_FOOT].rx = 15.0f + std::cos(t * 0.3f) * 4.0f;
  }

  // State 6: Backflip (Salto)
  void pose_salto(JointRot out[JOINT_COUNT_USED], float t, float startTime) {
    zero_pose(out);
    float elapsed = t - startTime;

    // Окно сальто = 1.2 секунды
    float phase = 0.0f;
    if (elapsed > 0.0f) {
        phase = std::min(elapsed / 1.2f, 1.0f);
    }

    // Дуга группировки (0.0 -> 1.0 -> 0.0)
    float tuckArc = std::sin(phase * 3.14159f);

    // 1. БЕДРА - Подтягиваем колени к груди
    float hipTuck = 100.0f * tuckArc; 
    out[J_L_UPLEG].rz = hipTuck;
    out[J_R_UPLEG].rz = hipTuck;

    // 2. КОЛЕНИ - Сгибаем
    float kneeTuck = -120.0f * tuckArc; 
    out[J_L_LEG].rz = kneeTuck;
    out[J_R_LEG].rz = kneeTuck;

    // 3. РУКИ - Вытягиваем вперед через ry (проверенная ось маха)
    // ry: 78 (вниз) -> -12 (вперед/вверх) на пике группировки
    out[J_L_ARM].rx = 0.0f;
    out[J_L_ARM].ry = 78.0f - 90.0f * tuckArc;
    out[J_L_ARM].rz = 0.0f;
    
    out[J_R_ARM].rx = 0.0f;
    out[J_R_ARM].ry = 78.0f - 90.0f * tuckArc;
    out[J_R_ARM].rz = 0.0f;

    // 4. ЛОКТИ - Сгибаем через rz (проверенная ось)
    float elbowTuck = -90.0f * tuckArc;
    out[J_L_FOREARM].rx = 0.0f;
    out[J_L_FOREARM].ry = 0.0f;
    out[J_L_FOREARM].rz = elbowTuck;
    
    out[J_R_FOREARM].rx = 0.0f;
    out[J_R_FOREARM].ry = 0.0f;
    out[J_R_FOREARM].rz = elbowTuck;

    // 5. СПИНА - Скручивается навстречу коленям
    out[J_SPINE].rx = 45.0f * tuckArc;
    out[J_CHEST].rx = 30.0f * tuckArc;
  }

  // State 7: Прыжок с согнутыми ногами и руками (Cannonball Jump)
  void pose_bent_jump(JointRot out[JOINT_COUNT_USED], float t, float startTime) {
    zero_pose(out);
    float elapsed = t - startTime;

    // Окно прыжка = 1.0 секунда
    float phase = 0.0f;
    if (elapsed > 0.0f) {
        phase = std::min(elapsed / 1.0f, 1.0f);
    }

    // Дуга прыжка (0.0 -> 1.0 -> 0.0) для плавного сжатия и разжатия
    float jumpArc = std::sin(phase * 3.14159f);

    // 1. БЕДРА - Подтягиваем вперед и вверх
    float hipBend = 80.0f * jumpArc;
    out[J_L_UPLEG].rz = hipBend;
    out[J_R_UPLEG].rz = hipBend;

    // 2. КОЛЕНИ - Сильно сгибаем
    float kneeBend = -110.0f * jumpArc;
    out[J_L_LEG].rz = kneeBend;
    out[J_R_LEG].rz = kneeBend;

    // 3. РУКИ (Плечи) - Слегка выводим вперед через ry (проверенная ось)
    out[J_L_ARM].rx = 0.0f;
    out[J_L_ARM].ry = 78.0f - 30.0f * jumpArc; // 78 (вниз) -> 48 (вперед)
    out[J_L_ARM].rz = 0.0f;

    out[J_R_ARM].rx = 0.0f;
    out[J_R_ARM].ry = 78.0f - 30.0f * jumpArc;
    out[J_R_ARM].rz = 0.0f;

    // 4. ЛОКТИ - Сгибаем через rz (проверенная ось этого скелета)
    float elbowBend = -100.0f * jumpArc;
    out[J_L_FOREARM].rx = 0.0f;
    out[J_L_FOREARM].ry = 0.0f;
    out[J_L_FOREARM].rz = elbowBend;

    out[J_R_FOREARM].rx = 0.0f;
    out[J_R_FOREARM].ry = 0.0f;
    out[J_R_FOREARM].rz = elbowBend;

    // 5. СПИНА - Слегка наклоняем вперед для естественной группировки
    out[J_SPINE].rx = 20.0f * jumpArc;
  }

  // State 8: Katy Perry Swish Swish (3 Gold Moves Choreography)
  void pose_swish(JointRot out[JOINT_COUNT_USED], float t) {
    zero_pose(out);
    float loopTime = std::fmod(t, 8.0f); // 8-second dance loop

    // Calculate smooth blend weights for each of the 6 choreography phases
    float phases[6] = {0.0f, 2.0f, 4.0f, 5.0f, 6.0f, 7.0f};
    float w[6] = {0};
    for (int i = 0; i < 6; ++i) {
        float start = phases[i];
        float end = (i == 5) ? 8.0f : phases[i+1];
        float margin = 0.3f; // 0.3s crossfade
        
        float t_val = loopTime;
        if (i == 0 && t_val > 8.0f - margin) t_val -= 8.0f; // wrap-around
        
        if (t_val < start - margin || t_val > end) {
            w[i] = 0.0f;
        } else if (t_val >= start && t_val <= end - margin) {
            w[i] = 1.0f;
        } else if (t_val < start) {
            float t_blend = (t_val - (start - margin)) / margin;
            w[i] = 0.5f - 0.5f * std::cos(3.14159f * t_blend);
        } else {
            float t_blend = (t_val - (end - margin)) / margin;
            w[i] = 0.5f + 0.5f * std::cos(3.14159f * t_blend);
        }
    }

    // Base values (T-pose or Stand)
    float l_arm_ry = 78.0f, r_arm_ry = 78.0f;
    float l_arm_rz = 0.0f,  r_arm_rz = 0.0f;
    float l_elbow = 0.0f,   r_elbow = 0.0f;
    float l_hip_rz = 0.0f,  r_hip_rz = 0.0f;
    float l_hip_rx = 0.0f,  r_hip_rx = 0.0f;
    float l_knee = 0.0f,    r_knee = 0.0f;
    float spine_rx = 0.0f,  spine_rz = 0.0f;

    // --- Phase 0: Gold Move 1 ---
    // Raise left elbow while moving forward.
    if (w[0] > 0.0f) {
        float walk = std::sin(t * 8.0f);
        l_hip_rz += w[0] * (walk * 30.0f);
        r_hip_rz += w[0] * (-walk * 30.0f);
        l_knee   += w[0] * ((walk > 0.0f) ? -walk * 30.0f : 0.0f);
        r_knee   += w[0] * ((walk < 0.0f) ? walk * 30.0f : 0.0f);
        
        // Raise left elbow (arm forward/out, elbow bent)
        l_arm_ry += w[0] * (-78.0f);  // 0 = forward
        l_arm_rz += w[0] * (-45.0f);  // out to side
        l_elbow  += w[0] * (-100.0f); // sharply bent
    }

    // --- Phase 1: Gold Move 2 ---
    // Exchange right hand front, left hand near shoulder, walking left.
    if (w[1] > 0.0f) {
        float walk = std::sin(t * 6.0f);
        l_hip_rx += w[1] * (walk * 15.0f);
        r_hip_rx += w[1] * (walk * 15.0f); // sidestep
        
        float exch = std::sin(t * 4.0f); 
        float right_front = (exch + 1.0f) * 0.5f; 
        float left_front  = (-exch + 1.0f) * 0.5f; 

        // Exchange arms consecutively
        r_arm_ry += w[1] * (right_front * -78.0f + left_front * -50.0f);
        r_elbow  += w[1] * (right_front * -20.0f + left_front * -120.0f);
        
        l_arm_ry += w[1] * (left_front * -78.0f + right_front * -50.0f); 
        l_elbow  += w[1] * (left_front * -20.0f + right_front * -120.0f);
    }

    // --- Phase 2: Gold Move 3 - P1 ---
    // Left hand on hips, right hand up, left leg front
    if (w[2] > 0.0f) {
        l_arm_rz += w[2] * (-30.0f);
        l_elbow  += w[2] * (-100.0f);
        r_arm_ry += w[2] * (-168.0f); // -90 = straight up
        l_hip_rz += w[2] * (30.0f);
        l_knee   += w[2] * (-15.0f);
    }

    // --- Phase 3: Gold Move 3 - P2 ---
    // Bend body left, left hand hips, right hand 'stop' sign, knees together
    if (w[3] > 0.0f) {
        spine_rz += w[3] * (-25.0f); // bend left
        l_arm_rz += w[3] * (-30.0f);
        l_elbow  += w[3] * (-100.0f);
        
        r_arm_rz += w[3] * (70.0f);  // arm out to right side
        r_elbow  += w[3] * (-90.0f); // stop sign
        r_arm_ry += w[3] * (-78.0f); // horizontal
    }

    // --- Phase 4: Gold Move 3 - P3 ---
    // Left hand down, right hand up, right leg triangle
    if (w[4] > 0.0f) {
        r_arm_ry += w[4] * (-168.0f); // up
        r_hip_rz += w[4] * (35.0f);   // lift knee
        r_hip_rx += w[4] * (30.0f);   // out to side
        r_knee   += w[4] * (-100.0f); // triangle bend
    }

    // --- Phase 5: Gold Move 3 - P4 ---
    // Obtuse angle hands, lean backwards
    if (w[5] > 0.0f) {
        l_arm_ry += w[5] * (-120.0f); // high forward
        l_arm_rz += w[5] * (-45.0f);  // out
        r_arm_ry += w[5] * (-120.0f); 
        r_arm_rz += w[5] * (45.0f);   // out
        spine_rx += w[5] * (-25.0f);  // lean backwards
    }

    // Apply accumulated blends
    out[J_L_ARM].ry = l_arm_ry;
    out[J_R_ARM].ry = r_arm_ry;
    out[J_L_ARM].rz = l_arm_rz;
    out[J_R_ARM].rz = r_arm_rz;
    out[J_L_FOREARM].rz = l_elbow;
    out[J_R_FOREARM].rz = r_elbow;
    
    out[J_L_UPLEG].rz = l_hip_rz;
    out[J_R_UPLEG].rz = r_hip_rz;
    out[J_L_UPLEG].rx = l_hip_rx;
    out[J_R_UPLEG].rx = r_hip_rx;
    out[J_L_LEG].rz = l_knee;
    out[J_R_LEG].rz = r_knee;

    out[J_SPINE].rx = spine_rx;
    out[J_SPINE].rz = spine_rz;
  }

  // State 9: The Floss (3 Gold Moves Choreography)
  void pose_floss(JointRot out[JOINT_COUNT_USED], float t) {
    zero_pose(out);
    float loopTime = std::fmod(t, 8.0f); // 8-second sequence

    // 3 Phases: GM1 (0-1.5s), GM2 (1.5-3.0s), GM3 Floss (3.0-8.0s)
    float phases[4] = {0.0f, 1.5f, 3.0f, 8.0f};
    float w[3] = {0};
    for (int i = 0; i < 3; ++i) {
        float start = phases[i];
        float end = phases[i+1];
        float margin = 0.3f; 
        
        float t_val = loopTime;
        if (i == 0 && t_val > 8.0f - margin) t_val -= 8.0f; 
        
        if (t_val < start - margin || t_val > end) {
            w[i] = 0.0f;
        } else if (t_val >= start && t_val <= end - margin) {
            w[i] = 1.0f;
        } else if (t_val < start) {
            float t_blend = (t_val - (start - margin)) / margin;
            w[i] = 0.5f - 0.5f * std::cos(3.14159f * t_blend);
        } else {
            float t_blend = (t_val - (end - margin)) / margin;
            w[i] = 0.5f + 0.5f * std::cos(3.14159f * t_blend);
        }
    }

    float l_arm_ry = 78.0f, r_arm_ry = 78.0f;
    float l_arm_rz = 0.0f,  r_arm_rz = 0.0f;
    float spine_rz = 0.0f;
    float l_hip_rx = 0.0f,  r_hip_rx = 0.0f; // Leg sway (shifts hips)

    // --- Phase 0: Gold Move 1 ---
    // Arms LEFT, Hips RIGHT.
    if (w[0] > 0.0f) {
        l_arm_ry += w[0] * (0.0f);   // 78
        l_arm_rz += w[0] * (-45.0f); // Left arm out left
        r_arm_ry += w[0] * (-18.0f); // 60 = slightly front to avoid belly clipping
        r_arm_rz += w[0] * (-45.0f); // Right arm across left
        
        // Hips RIGHT
        spine_rz += w[0] * (-25.0f); // Upper body rolls left
        l_hip_rx += w[0] * (-15.0f); // Legs swing left
        r_hip_rx += w[0] * (-15.0f);
    }

    // --- Phase 1: Gold Move 2 ---
    // Arms RIGHT, crossed (Left front, Right back), Hips LEFT.
    if (w[1] > 0.0f) {
        l_arm_ry += w[1] * (-28.0f); // 78 - 28 = 50 (front)
        l_arm_rz += w[1] * (45.0f);  // across right
        r_arm_ry += w[1] * (32.0f);  // 78 + 32 = 110 (back)
        r_arm_rz += w[1] * (45.0f);  // out right
        
        // Hips LEFT
        spine_rz += w[1] * (25.0f);  // Upper body rolls right
        l_hip_rx += w[1] * (15.0f);  // Legs swing right
        r_hip_rx += w[1] * (15.0f);
    }

    // --- Phase 2: Gold Move 3 (The Floss) ---
    if (w[2] > 0.0f) {
        float phase_t = std::max(0.0f, loopTime - 3.0f);
        // Integrate speed to get f: Starts at 1.57 (PI/2 = Arms Right)
        float f = 1.5708f + 6.0f * phase_t + 0.6f * phase_t * phase_t;

        float sin_f = std::sin(f);
        float cos_f = std::cos(f);

        float arm_sway = sin_f * 45.0f; 
        l_arm_rz += w[2] * (arm_sway);
        r_arm_rz += w[2] * (arm_sway);

        // Crossing logic: 
        // When cos_f > 0 (swinging Right): Left is front (-ry), Right is back (+ry)
        l_arm_ry += w[2] * (-cos_f * 35.0f);
        r_arm_ry += w[2] * (cos_f * 35.0f);

        // Hips opposite to arms (sin_f > 0 means Arms Right, so Hips Left)
        spine_rz += w[2] * (sin_f * 25.0f); 
        l_hip_rx += w[2] * (sin_f * 15.0f);
        r_hip_rx += w[2] * (sin_f * 15.0f);
    }

    // Apply
    out[J_L_ARM].ry = l_arm_ry;
    out[J_R_ARM].ry = r_arm_ry;
    out[J_L_ARM].rz = l_arm_rz;
    out[J_R_ARM].rz = r_arm_rz;
    out[J_L_FOREARM].rz = -15.0f; // slight relaxed elbow bend
    out[J_R_FOREARM].rz = -15.0f;
    
    // Explicit hip translation via leg sway and spine roll
    out[J_L_UPLEG].rx = l_hip_rx;
    out[J_R_UPLEG].rx = r_hip_rx;
    out[J_SPINE].rz = spine_rz;
    out[J_CHEST].rz = spine_rz * 0.5f; 
  }

  // Central pose router evaluating continuous states
  void get_pose_for_state(JointRot out[JOINT_COUNT_USED], MotionState state,
                          float stateTime) {
    if (state == STATE_RUNNING) {
      pose_run(out, stateTime);
    } else if (state == STATE_JUMP) {
      pose_jump(out, stateTime, 0.0f);
    } else if (state == STATE_SLIDING) {
      pose_state4(out, stateTime);
    } else if (state == STATE_LANDING) {
      float speed = 8.0f;
      float local_time = stateTime * speed;
      int step = static_cast<int>(local_time);
      if (step >= 6) {
        pose_frame(out, 20);
      } else {
        int frame = 14 + step;
        int next_frame = 14 + step + 1;
        float frame_t = local_time - std::floor(local_time);
        JointRot src[JOINT_COUNT_USED], dst[JOINT_COUNT_USED];
        pose_frame(src, frame);
        pose_frame(dst, next_frame);
        blend_poses(out, src, dst, frame_t);
      }
    } else if (state == STATE_STAND) {
      pose_stand(out, stateTime);
    } else if (state == STATE_ANTIGRAVITY) {
      pose_antigravity(out, stateTime);
    } else if (state == STATE_SALTO) {
      pose_salto(out, stateTime, 0.0f);
    } else if (state == STATE_BENT_JUMP) {
      pose_bent_jump(out, stateTime, 0.0f);
    } else if (state == STATE_SWISH) {
      pose_swish(out, stateTime);
    } else if (state == STATE_FLOSS) {
      pose_floss(out, stateTime);
    } else {
      zero_pose(out);
    }
  }

public:
  [[nodiscard]] std::string getTypeName() const override {
    return "animationModelNathanHuman";
  }
  [[nodiscard]] std::unique_ptr<arkheon::astsim::IModel>
  clone() const override {
    return std::make_unique<CustomAnimationModel>(*this);
  }

  // Called from plugin tick() — safe to poll platform input here.
  void pollInput(double /*dt*/) {
    // Keys 1-9 map to Stand, Run, Jump, Split, Land, Salto, BentJump, Swish, Floss
    static const int keys[9] = {0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39};
    static const MotionState states[9] = {STATE_STAND,     STATE_RUNNING,
                                          STATE_JUMP,      STATE_SLIDING,
                                          STATE_LANDING,   STATE_SALTO,
                                          STATE_BENT_JUMP, STATE_SWISH,
                                          STATE_FLOSS};

    for (int k = 0; k < 9; ++k) {
      const bool pressed = (GetAsyncKeyState(keys[k]) & 0x8000) != 0;
      if (pressed && !key_held_[k]) {
        if (states[k] != current_state_) {
          pending_state_ = states[k];
          has_pending_state_ = true;
        }
      }
      key_held_[k] = pressed;
    }
  }

  [[nodiscard]] bool
  evaluate(const arkheon::astsim::AnimationModelInput &input,
           arkheon::astsim::AnimationModelOutput &output) override {
    const float dt = static_cast<float>(
        input.deltaTimeSeconds > 0.0 ? input.deltaTimeSeconds : 0.02);
    const double simTime = input.simulationTimeSeconds;

    pollInput(dt);

    // Consume pending state triggers from user input thread
    if (has_pending_state_) {
      MotionState requested = pending_state_;
      has_pending_state_ = false;

      if (requested != current_state_) {
        // Snapshot actual current visual pose to avoid pops
        if (transitioning_) {
          JointRot src[JOINT_COUNT_USED], dst[JOINT_COUNT_USED];
          get_pose_for_state(src, prev_state_,
                             static_cast<float>(simTime - state_start_time_));
          get_pose_for_state(dst, current_state_,
                             static_cast<float>(simTime - state_start_time_));
          blend_poses(snapshot_pose_, src, dst, smoothstep(blend_t_));
        } else {
          get_pose_for_state(snapshot_pose_, current_state_,
                             static_cast<float>(simTime - state_start_time_));
        }

        prev_state_ = current_state_;
        current_state_ = requested;
        state_start_time_ = simTime;
        transitioning_ = true;
        blend_t_ = 0.0f;
      }
    }

    // Select dynamic transition speed: snappy for all states
    float transition_dur = 0.12f;

    // Advance blend transition
    if (transitioning_) {
      blend_t_ += dt / transition_dur;
      if (blend_t_ >= 1.0f) {
        blend_t_ = 1.0f;
        transitioning_ = false;
      }
    }

    // Build the current target pose based on the state machine
    JointRot current_pose[JOINT_COUNT_USED];
    float stateTime = static_cast<float>(simTime - state_start_time_);

    if (current_state_ == STATE_STAND) {
      pose_stand(current_pose, stateTime);
    } else if (current_state_ == STATE_RUNNING) {
      pose_run(current_pose, stateTime);
    } else {
      // Fallback to other procedural states
      get_pose_for_state(current_pose, current_state_, stateTime);
    }

    if (transitioning_) {
      JointRot blended[JOINT_COUNT_USED];
      blend_poses(blended, snapshot_pose_, current_pose, smoothstep(blend_t_));
      for (int i = 0; i < JOINT_COUNT_USED; ++i)
        current_pose[i] = blended[i];
    }

    output.clearExistingJointOverrides = true;

    auto toRad = [](float deg) {
      return static_cast<double>(deg * 3.14159f / 180.0f);
    };

    auto resolveId = [&](const std::string &externalName) -> std::string {
      for (const auto &j : input.entity.joints) {
        if (j.externalJointName == externalName)
          return j.jointId;
      }
      return externalName;
    };

    auto push = [&](const std::string &externalName, const JointRot &rot) {
      arkheon::astsim::AnimationJointOverride ov;
      ov.jointId = resolveId(externalName);
      ov.xRad = toRad(rot.rx);
      ov.yRad = toRad(rot.ry);
      ov.zRad = toRad(rot.rz);
      output.jointOverrides.push_back(std::move(ov));
    };

    push("leftHip", current_pose[J_L_UPLEG]);
    push("rightHip", current_pose[J_R_UPLEG]);
    push("leftKnee", current_pose[J_L_LEG]);
    push("rightKnee", current_pose[J_R_LEG]);
    push("leftAnkle", current_pose[J_L_FOOT]);
    push("rightAnkle", current_pose[J_R_FOOT]);
    push("spine", current_pose[J_SPINE]);
    push("chest", current_pose[J_CHEST]);
    push("leftShoulder", current_pose[J_L_ARM]);
    push("rightShoulder", current_pose[J_R_ARM]);
    push("leftElbow", current_pose[J_L_FOREARM]);
    push("rightElbow", current_pose[J_R_FOREARM]);

    return true;
  }
};

} // namespace

int SimCharAnimCustomModelPlugin::getInterfaceVersion() const { return 1; }

arkheon::astlib::PluginMetadata
SimCharAnimCustomModelPlugin::getMetadata() const {
  arkheon::astlib::PluginMetadata m;
  m.setPluginId("sim-char-anim-custom-model");
  m.setVersion("1.0.0");
  return m;
}

void SimCharAnimCustomModelPlugin::initialize(
    arkheon::astlib::PluginContext &context) {
  initialized_ = true;
  shutdown_ = false;
  modelRegistered_ = false;
  modelType_ = "animationModelNathanHuman";
  modelFactoryRegistry_ = nullptr;

  if (context.services) {
    auto *raw = context.services->getService(
        arkheon::astsim::IModelPluginService::kPluginServiceId);
    auto *svc = static_cast<arkheon::astsim::IModelPluginService *>(raw);
    if (svc)
      modelFactoryRegistry_ = &svc->modelFactoryRegistry();
  }

  if (modelFactoryRegistry_) {
    modelFactoryRegistry_->unregisterFactory(modelType_);
    modelRegistered_ = modelFactoryRegistry_->registerFactory(
        modelType_, std::make_unique<CustomAnimationModel>());
  }
}

void SimCharAnimCustomModelPlugin::tick(double dt) {
  // pollInput is now called inside evaluate.
}

void SimCharAnimCustomModelPlugin::shutdown() {
  if (modelFactoryRegistry_ && modelRegistered_)
    modelFactoryRegistry_->unregisterFactory(modelType_);
  modelRegistered_ = false;
  shutdown_ = true;
  modelFactoryRegistry_ = nullptr;
}

} // namespace arkheon::sample::simcharanimcustommodel

extern "C" {
ARKHEON_ASTLIB_API arkheon::astlib::IPlugin *create_plugin() {
  return new arkheon::sample::simcharanimcustommodel::
      SimCharAnimCustomModelPlugin();
}
ARKHEON_ASTLIB_API void destroy_plugin(arkheon::astlib::IPlugin *plugin) {
  delete plugin;
}
ARKHEON_ASTLIB_API const char *get_plugin_signature() {
  return "ARKHEON_PLUGIN_V1";
}
}