/*
 * HangprinterKinematics.h
 *
 *  Created on: 24 Nov 2017
 *      Author: David
 */

#ifndef SRC_MOVEMENT_KINEMATICS_HANGPRINTERKINEMATICS_H_
#define SRC_MOVEMENT_KINEMATICS_HANGPRINTERKINEMATICS_H_

#include "RoundBedKinematics.h"

#if SUPPORT_HANGPRINTER
#include "axis_prediction.h"

#define HANGPRINTER_DUAL_CAN		(NUM_CAN_PORTS > 1)

// Different modes can be configured for different tradeoffs in terms of printing volumes and speeds
enum class HangprinterAnchorMode {
	None = 0, // No workspace restriction
	LastOnTop = 1, // Results in a pyramid plus a prism below if the lower anchors are above the printing bed
	AllOnTop = 2, // Vertical prism under or above the perimeter
	CubeCorner = 3, // Four upper then four corresponding lower corners, plus lower prism
};

constexpr size_t HANGPRINTER_MAX_ANCHORS = 8;
// Three force rows, plus three moment rows when attachments are configured
constexpr size_t HANGPRINTER_MAX_ROWS = 6;

class HangprinterKinematics : public RoundBedKinematics
{
public:
	static Kinematics *_ecv_from _ecv_null Create(const char *_ecv_array _ecv_null name, int legacyNumber) noexcept;

	// Overridden base class functions. See Kinematics.h for descriptions.
	bool Configure(unsigned int mCode, GCodeBuffer& gb, const StringRef& reply, bool& error) THROWS(GCodeException) override;
	MovementError CartesianToMotorSteps(const float machinePos[], const float stepsPerMm[], size_t numVisibleAxes, size_t numTotalAxes, int32_t motorPos[], bool isCoordinated) const noexcept override;
	bool HasHistoryPhysicsState() const noexcept override { return true; }
	MovementError PlanMove(const float machinePos[], const float stepsPerMm[], size_t numVisibleAxes, size_t numTotalAxes,
							int32_t motorPos[], bool isCoordinated, hp_physics_move_transition& transition) const noexcept override;
	void PlanRawMotorMove(const int32_t motorPos[], const float stepsPerMm[], size_t numVisibleAxes, size_t numTotalAxes,
							hp_physics_move_transition& transition) const noexcept override;
	void CommitPlannedMove(const int32_t motorPos[], const hp_physics_move_transition& transition, size_t numTotalAxes) noexcept override;
	void CommitExecutedMove(const int32_t motorPos[], const hp_physics_move_transition& transition, size_t numTotalAxes) noexcept override;
	void BeginReplayPlannedState() noexcept override;
	void ReplayPlannedMove(const int32_t motorPos[], const hp_physics_move_transition& transition, size_t numTotalAxes) noexcept override;
	void OnCoordinatesRebased(AxesBitmap rebasedAxes, const float machinePos[], size_t numVisibleAxes, size_t numTotalAxes) noexcept override;
	void OnSimulationModeChanged(SimulationMode simMode) noexcept override;
	// Explicit physical storage initialization (M666 D1): requires standstill and uniform drums at M666 T preload.
	void InitializePhysicalStorageState(const float machinePos[] = nullptr, const int32_t endpoints[] = nullptr) noexcept;
	void MotorStepsToCartesian(const int32_t motorPos[], const float stepsPerMm[], size_t numVisibleAxes, size_t numTotalAxes, float machinePos[]) const noexcept override;
	bool TryMotorStepsToCartesian(const int32_t motorPos[], const float stepsPerMm[], size_t numVisibleAxes, size_t numTotalAxes, float machinePos[]) const noexcept override;
	bool SupportsAutoCalibration() const noexcept override { return true; }
	bool IsReachable(float axesCoords[MaxAxes], AxesBitmap axes) const noexcept override;
	void SetCalibrationDefaults() noexcept override { Init(false); }
#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
	bool WriteCalibrationParameters(FileStore *f) const noexcept override;
#endif
	LimitPositionResult LimitPosition(float finalCoords[], const float *_ecv_array _ecv_null initialCoords, size_t numAxes, AxesBitmap axesToLimit, bool isCoordinated, bool applyM208Limits) const noexcept override;
	void GetAssumedInitialPosition(size_t numAxes, float positions[]) const noexcept override;
	HomingMode GetHomingMode() const noexcept override { return HomingMode::homeIndividualDrives; }
	float GetEndstopPosition(size_t drive, bool highEnd) noexcept override;
	AxesBitmap AxesAssumedHomed(AxesBitmap g92Axes) const noexcept override;
	AxesBitmap MustBeHomedAxes(AxesBitmap axesMoving, bool disallowMovesBeforeHoming) const noexcept override;
	AxesBitmap GetHomingFileName(AxesBitmap toBeHomed, AxesBitmap alreadyHomed, size_t numVisibleAxes, const StringRef& filename) const noexcept override;
	LogicalDrivesBitmap GetControllingDrives(size_t axis, bool forHoming) const noexcept override;
#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
	bool WriteResumeSettings(FileStore *f) const noexcept override;
#endif
#if HANGPRINTER_DUAL_CAN
	GCodeResult ReadODrive3AxisForce(DriverId driver, const StringRef& reply,
																					float setTorqueConstants[] _ecv_null = nullptr, uint32_t setMechanicalAdvantage[] _ecv_null = nullptr,
																					uint32_t setSpoolGearTeeth[] _ecv_null = nullptr, uint32_t setMotorGearTeeth[] _ecv_null = nullptr,
																					float setSpoolRadii[] _ecv_null = nullptr) THROWS(GCodeException);
	GCodeResult ReadODrive3Encoder(DriverId driver, GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);
	GCodeResult SetODrive3TorqueMode(DriverId driver, float force_Newton, const StringRef& reply,
																					uint32_t setMechanicalAdvantage[] _ecv_null = nullptr,
																					uint32_t setSpoolGearTeeth[] _ecv_null = nullptr, uint32_t setMotorGearTeeth[] _ecv_null = nullptr,
																					float setSpoolRadii[] _ecv_null = nullptr) noexcept;
#endif
#if HANGPRINTER_DUAL_CAN
	// G28 without a homing file: find the nozzle with torque mode and encoders. See HangprinterHoming.cpp
	GCodeResult StartHoming(const StringRef& reply) noexcept;
	GCodeResult ContinueHoming(float machinePos[3], const StringRef& reply) noexcept;
	void StopHoming() noexcept;
	void EmergencyStopHoming() noexcept;
	GCodeResult ReferenceEncodersAtOrigin(const StringRef& reply) noexcept;
	float StrainTuningLift() const noexcept;					// how high G28 lifts the nozzle after the search, if more than usual
#endif

	GCodeResult ComputeODrive3TorqueFromForce(DriverId driver, float force_Newton, float& motorTorque_Nm,
																					bool& positionMode, const StringRef& reply) const noexcept;

    // Read-only evaluation at a supplied physics/contact state. The reference home
    // uses the configured home tension with equal strand sharing.
    bool EvaluateAtPhysicsState(const float pos[3], const hp_physics_state& state, float corrections[],
                                const hp_sheave_route *routes = nullptr, size_t routeCount = 0) const noexcept;
    bool ReconstructAtPhysicsState(const int32_t motorPos[], const hp_physics_state& state, float pos[],
                                   const hp_sheave_route *routes = nullptr, size_t routeCount = 0) const noexcept;
    bool EvaluateSheavePayout(const float pos[3], const hp_sheave_route routes[],
                              size_t count, float corrections[]) const noexcept;
    bool ReconstructAtSheaveState(const int32_t motorPos[], const hp_sheave_route routes[],
                                  size_t count, float pos[]) const noexcept;
    const hp_physics_state& GetExecutedPhysicsState() const noexcept { return executedState; }
    const hp_physics_state& GetPlannedPhysicsState() const noexcept { return plannedState; }

protected:
	DECLARE_OBJECT_MODEL_WITH_ARRAYS


private:
	bool ValidSheaveState(const hp_sheave_route routes[], size_t count) const noexcept;
	static KinematicsTypeDescriptor hangprinterKinematicsDescriptor;

	enum class FlexAlgorithm : uint8_t { None = 0, Qp = 1, Tikhonov = 2 };

	// Basic facts about movement system
	static constexpr const char*_ecv_array ANCHOR_CHARS = "ABCDIJLO";
	static constexpr size_t DefaultNumAnchors = 4;

	HangprinterKinematics() noexcept;

	void Init(bool initializePhysicalState = true) noexcept;
	void Recalc() noexcept;
	void UpdateHomeFlex() noexcept;
	void ForwardTransform(float const distances[HANGPRINTER_MAX_ANCHORS], float machinePos[3]) const noexcept;
	float MotorStepsToRelativePayout(const int32_t motorPos, size_t axis) const noexcept;
	void RoutedLengths(const float pos[3], float lengths[]) const noexcept;
	float RelativePayoutToMotorSteps(float payout, size_t i) const noexcept;
	float LineLength(const float pos[3], size_t i, float exit[3]) const noexcept;
	float LineTurn(const float pos[3], size_t i, const float exit[3], float normal[3]) const noexcept;
	void LineExits(const float pos[3], float exits[HANGPRINTER_MAX_ANCHORS][3]) const noexcept;

	void PrintParameters(const StringRef& reply) const noexcept;			// Print all the parameters for debugging

	// The real defaults are in the cpp file
	HangprinterAnchorMode anchorMode = HangprinterAnchorMode::None;
	size_t numAnchors = DefaultNumAnchors;
	float printRadius = 0.0F;
	float anchors[HANGPRINTER_MAX_ANCHORS][3];
	// Swivel pulley at each anchor: wheel radius (0 is a pinhole) and the unit
	// direction the line travels as it enters. Anchors are then the entry points.
	float pulleyRadii[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float swivelAxes[HANGPRINTER_MAX_ANCHORS][3] = { { 0.0F } };

	// Line buildup compensation configurables

	/* The real defaults are in the Init() function, since we sometimes need to reset defaults during runtime */
	float spoolBuildupFactor = 0.0F;
	float spoolRadii[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	uint32_t mechanicalAdvantage[HANGPRINTER_MAX_ANCHORS] = { 0 };
	uint32_t linesPerSpool[HANGPRINTER_MAX_ANCHORS] = { 0 };
	uint32_t motorGearTeeth[HANGPRINTER_MAX_ANCHORS] = { 0 };
	uint32_t spoolGearTeeth[HANGPRINTER_MAX_ANCHORS] = { 0 };
	uint32_t fullStepsPerMotorRev[HANGPRINTER_MAX_ANCHORS] = { 0 };

	// Flex compensation configurables
	float moverWeight_kg = 0.0F;
	float springKPerUnitLength = 0.0F;
	uint32_t linesPerAxis[HANGPRINTER_MAX_ANCHORS] = { 0 };
	float minForce_Newton[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float maxForce_Newton[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float guyWireLengths[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	// Extra free rope per path on the mover, in mm at carrying-leg tension (M666.1 L).
	float effectorReevingLengths[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	// Rope on a drum of radius R sinks by spoolFlattening * T / R under tension T (mm²/N),
	// and strained storage keeps wound rope at its winding strain T / springKPerUnitLength.
	float spoolFlattening = 0.0F;
	bool strainedSpoolStorage = false;
	// Line attachment points on the mover, relative to its centre of mass
	float attachments[HANGPRINTER_MAX_ANCHORS][3] = { { 0.0F } };
	float torqueConstants[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	// Direction-total tension in each line when the motor positions were zeroed at the origin (G5)
	float homeTension[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	// Direction-total tension at which prewound material on each drum was stored (S6; default 0 N, independent of G5 homeTension)
	float initialStorageTension[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	// L3 series structural compliance per axis in mm/N (frame, anchors, drives; default 0.0, never enters S4 spool storage)
	float structuralCompliance[HANGPRINTER_MAX_ANCHORS] = { 0.0F };

	FlexAlgorithm flexAlgorithm = FlexAlgorithm::Qp;
	bool flexEnabled = false;
	// A mode change does not physically tension the lines. Keep the old pose
	// for these endpoints until a move applies the new compensation.
	mutable bool flexChangePending = false;
	int32_t motorPosBeforeFlexChange[HANGPRINTER_MAX_ANCHORS] = { 0 };
	float posBeforeFlexChange[3] = { 0.0F };
	// Whether the motors have reeled in the modeled line stretch. Only a Cartesian move changes this: M666 F, G28 and G92
	// leave the lines as they are. While it differs from flexEnabled, the next Cartesian move applies or removes the stretch.
	bool plannedStretchApplied = false;
	bool executedStretchApplied = false;
	// Last Cartesian position that was planned, set by G92 or reconstructed from the motors. A failed forward transform
	// reports it instead of leaving motor positions in the caller's Cartesian array; the caller treats it as unknown.
	mutable float lastCartesianPos[3] = { 0.0F };
	void RecordKnownCartesianPos(const float pos[]) const noexcept;

	bool ignoreGravity = false;
	bool ignorePretension = false;

	// Derived parameters
	float k0[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float spoolRadiiSq[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float k2[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float stepsPerMmAtOrigin[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	bool useConstantSpoolModel[HANGPRINTER_MAX_ANCHORS] = { false };
	float distancesOrigin[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	// Stretch present at the origin because of homeTension
	float homeFlex[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float homeForce[HANGPRINTER_MAX_ANCHORS] = { 0.0F };	// line forces at the origin when the motors stand at 0: M666 T, or what G28 left there if T is not set
	bool homeForceFromHoming = false;
	bool tightenedByHoming = false;								// G28 has set the tension, so it is known even while flex is off
	// How much the lines are stretched now, in mm, if it is not what the stretch model says: after M666 has changed the
	// model, or when G28 has just found the nozzle. The next move replaces it
	float heldStretch[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	bool heldStretchKnown = false;
	// 1 / (RMS attachment distance). Zero means no moment equations.
	float invAttachmentRadius = 0.0F;
	float printRadiusSquared = 0.0F;

	// Reusable dual-horizon history state (executed vs lookahead-planned).
	hp_physics_state executedState{};
	hp_physics_state plannedState{};
	uint32_t physicsGeneration = 1u;
	bool executedHasMotion = false;
	bool plannedHasMotion = false;
	// Strain storage tuning (G28 with spool history compensation): the search winds every line at a known pull and records
	// it. Below the coils it wound, the rope's history is unknown: paying out into it makes the history uncertain again
	float strainTuningHeight = 0.0F;							// M666.2 H: lift this high after the search, mm. Up to 3 means not at all
	uint32_t tunedFloorAxes = 0u;								// axes whose rope below the recorded coils is of unknown history
	bool strainTuning = false;									// this G28 records the winding
	bool strainTuningPending = false;							// it has handed the history over, but G28 has not ended yet

	bool HasStructuralCompliance() const noexcept;
	bool HasSpanCompliance() const noexcept;
	bool HasSpoolPhysicsConfigured() const noexcept;
	bool IsSpoolHistoryTracked() const noexcept;
	bool IsSpoolHistoryCompensated() const noexcept;
	bool IsSpoolHistoryActive() const noexcept;
	bool ValidPhysicsState(const hp_physics_state& state) const noexcept;
	bool HasAccumulatedPhysicalHistory(const hp_physics_state& state, bool hasMotion) const noexcept;
	void ComputeInitialStorageOmr(double omr0[HANGPRINTER_MAX_ANCHORS]) const noexcept;
	void ComputeSpanElasticCorrections(const float machinePos[3],
									   const float routedLengths[HANGPRINTER_MAX_ANCHORS],
									   float directionForces[HANGPRINTER_MAX_ANCHORS],
									   float elasticCorrections[HANGPRINTER_MAX_ANCHORS]) const noexcept;
	hp_physics_state MakeHomePhysicsState(uint32_t generation, bool uncertain) const noexcept;
	void ResetPhysicsStatesToOrigin(bool uncertain = true) noexcept;
	void SyncSinglePhysicsStateFlags(hp_physics_state& st, size_t oldNumAxes) const noexcept;
	void SyncPhysicsActiveFlags() noexcept;
	void ApplyParameterChangeToPhysicsStates(size_t oldNumAnchors, bool oldTracked, bool storageLawChanged, bool stepScaleChanged) noexcept;
	void RebaseSinglePhysicsStateToPose(hp_physics_state& st, const float machinePos[], bool applyStretch) const noexcept;
	MovementError PoseToMotorSteps(const float machinePos[], bool applyStretch, bool declaring, int32_t motorPos[], hp_physics_move_transition& transition) const noexcept;
	bool ApplyMotorCommit(hp_physics_state& state, const int32_t motorPos[], const hp_physics_move_transition& transition) const noexcept;
	bool PaysBelowTuning(const hp_spool_axis_state& spool, size_t axis, double targetEnc) const noexcept;

	hp_span_model SpanModel(size_t axis) const noexcept;
	hp_winding_model WindingModel(size_t axis) const noexcept;
	void StaticForces(float const machinePos[3], float F[HANGPRINTER_MAX_ANCHORS]) const noexcept;
	struct StaticForcesConfig {
		bool ignoreGravity = false;
		bool ignorePretension = false;
		float massKg = 0.0f;
		float g = 9.81f;
		float lambda = 1e-3f;
		// Regularization of the force and moment equations. Balancing moments can
		// take tension changes that are large compared to the moment they correct,
		// so these equations are held much harder than lambda would.
		float lambdaMoments = 1e-5f;
		float tol = 1e-3f;
		float stepDamp = 0.75f;
		int maxItersTarget = 100;
		const float *Tmax = nullptr;
		const float *Tmin = nullptr;
	};
	struct StaticForcesResult {
		float *tensions = nullptr;
		float achievedForce[3] = { 0.0F };
		float requestedForce[3] = { 0.0F };
		float residual[3] = { 0.0F };
		float supportedGravityFrac = 0.0f;
	};
	void StaticForcesTikhonov(
		const float mover[3],
		const StaticForcesConfig &cfg,
		StaticForcesResult &out) const noexcept;
	void StaticForcesQp(
		const float mover[3],
		const StaticForcesConfig &cfg,
		StaticForcesResult &out) const noexcept;
	void PayoutCorrections(float const machinePos[3], float const distances[HANGPRINTER_MAX_ANCHORS],
	                   float flex[HANGPRINTER_MAX_ANCHORS], const hp_sheave_route *routes = nullptr,
	                   const hp_physics_state *state = nullptr, double *outOmr = nullptr) const noexcept;
	void PayoutCorrections(float const machinePos[3],
	                   float flex[HANGPRINTER_MAX_ANCHORS], const hp_sheave_route *routes = nullptr,
	                   const hp_physics_state *state = nullptr, double *outOmr = nullptr) const noexcept;


	struct SolverResult {
		float pos[3] = { 0.0F };
		bool converged{false};
		size_t iterations{0};
		float cost{std::numeric_limits<float>::infinity()};
	};

	void AccumulateJtJandGrad(float const J[HANGPRINTER_MAX_ANCHORS][3],
	                          float const residuals[HANGPRINTER_MAX_ANCHORS],
	                          float JTJ[3][3], float grad[3]) const noexcept;

	float ResidualsAndDerivatives(const float linePositions[HANGPRINTER_MAX_ANCHORS],
	                              float const pos[3],
	                              float residuals[HANGPRINTER_MAX_ANCHORS],
	                              float jacobian[HANGPRINTER_MAX_ANCHORS][3],
	                              float (*hessians)[3][3] = nullptr, const hp_sheave_route *routes = nullptr,
	                              const hp_physics_state *state = nullptr) const noexcept;

	SolverResult SolveHybrid(const float linePositions[HANGPRINTER_MAX_ANCHORS],
	                         float initial[3],
	                         float eta,
	                         float tol,
	                         size_t halleyIters,
	                         size_t maxIters, const hp_sheave_route *routes = nullptr,
	                         const hp_physics_state *state = nullptr) const noexcept;

#if HANGPRINTER_DUAL_CAN
	// Some CAN helpers
	struct ODriveAnswer {
		bool valid = false;
		float value = 0.0;
	};
	static ODriveAnswer GetODrive3MotorCurrent(DriverId driver, const StringRef& reply) THROWS(GCodeException);
	ODriveAnswer GetODrive3EncoderEstimate(DriverId driver, bool makeReference, const StringRef& reply, bool subtractReference) THROWS(GCodeException);
	static GCodeResult SetODrive3TorqueModeInner(DriverId driver, float torque_Nm, const StringRef& reply) noexcept;
	GCodeResult SetODrive3PosMode(DriverId driver, const StringRef& reply) noexcept;

	struct Homing;
	Homing *homing = nullptr;									// only allocated during G28
	void SetEncoderReferences(const DriverId drivers[], const float motorTurns[]) const noexcept;
	void PrepareForHomedPosition(const float machinePos[3], const float tension[]) noexcept;
	void StartStrainTuning(const float holdForce[]) noexcept;
	void RecordStrainTuning(const float encMm[], const float force[], float restMm[]) noexcept;
	void AlignStrainTuning(const float machinePos[3], const float tension[], float declaredPayout[]) noexcept;
	void EndStrainTuning(bool success) noexcept;
#endif
};

// Protocol copied from ODrive Firmware source:
// https://github.com/odriverobotics/ODrive/blob/0256229b229255551c183afc0df390111ae1fa52/Firmware/communication/can/can_simple.hpp
// and
// https://github.com/odriverobotics/ODrive/blob/0256229b229255551c183afc0df390111ae1fa52/GUI/src/assets/odriveEnums.json
class CANSimple {
	public:
	enum {
		MSG_CO_NMT_CTRL = 0x000,       // CANOpen NMT Message REC
		MSG_ODRIVE_HEARTBEAT,
		MSG_ODRIVE_ESTOP,
		MSG_GET_MOTOR_ERROR,  // Errors
		MSG_GET_ENCODER_ERROR,
		MSG_GET_SENSORLESS_ERROR,
		MSG_SET_AXIS_NODE_ID,
		MSG_SET_AXIS_REQUESTED_STATE,
		MSG_SET_AXIS_STARTUP_CONFIG,
		MSG_GET_ENCODER_ESTIMATES,
		MSG_GET_ENCODER_COUNT,
		MSG_SET_CONTROLLER_MODES,
		MSG_SET_INPUT_POS,
		MSG_SET_INPUT_VEL,
		MSG_SET_INPUT_TORQUE,
		MSG_SET_VEL_LIMIT,
		MSG_START_ANTICOGGING,
		MSG_SET_TRAJ_VEL_LIMIT,
		MSG_SET_TRAJ_ACCEL_LIMITS,
		MSG_SET_TRAJ_INERTIA,
		MSG_GET_IQ,
		MSG_GET_SENSORLESS_ESTIMATES,
		MSG_RESET_ODRIVE,
		MSG_GET_VBUS_VOLTAGE,
		MSG_CLEAR_ERRORS,
		MSG_CO_HEARTBEAT_CMD = 0x700,  // CANOpen NMT Heartbeat  SEND
	};
	static const int32_t CONTROL_MODE_VOLTAGE_CONTROL = 0;
	static const int32_t CONTROL_MODE_TORQUE_CONTROL = 1;
	static const int32_t CONTROL_MODE_VELOCITY_CONTROL = 2;
	static const int32_t CONTROL_MODE_POSITION_CONTROL = 3;
	static const int32_t INPUT_MODE_INACTIVE = 0;
	static const int32_t INPUT_MODE_PASSTHROUGH = 1;
	static const int32_t INPUT_MODE_VEL_RAMP = 2;
	static const int32_t INPUT_MODE_POS_FILTER = 3;
	static const int32_t INPUT_MODE_MIX_CHANNELS = 4;
	static const int32_t INPUT_MODE_TRAP_TRAJ = 5;
	static const int32_t INPUT_MODE_TORQUE_RAMP = 6;
	static const int32_t INPUT_MODE_MIRROR = 7;
	static const int32_t INPUT_MODE_TUNING = 8;
};

#endif // SUPPORT_HANGPRINTER

#endif /* SRC_MOVEMENT_KINEMATICS_HANGPRINTERKINEMATICS_H_ */
