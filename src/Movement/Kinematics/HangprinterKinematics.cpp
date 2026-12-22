/*
 * HangprinterKinematics.cpp
 *
 *  Created on: 24 Nov 2017
 *      Author: David
 */

#include "HangprinterKinematics.h"
#include "ForwardWorkspace.h"
#include "SwivelPulley.h"
#include "line_transforms.h"

#if SUPPORT_HANGPRINTER

#include <array>
#include <algorithm>
#include <cmath>
#include <limits>

#include <Platform/RepRap.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <GCodes/GCodes.h>
#include <Movement/Move.h>
#include <CAN/CanInterface.h>
#include <Math/Matrix.h>

#include <General/Portability.h>
#include <General/String.h>


// Object model table and functions
// Note: if using GCC version 7.3.1 20180622 and lambda functions are used in this table, you must compile this file with option -std=gnu++17.
// Otherwise the table will be allocated in RAM instead of flash, which wastes too much RAM.

// Macro to build a standard lambda function that includes the necessary type conversions
#define OBJECT_MODEL_FUNC(...) OBJECT_MODEL_FUNC_BODY(HangprinterKinematics, __VA_ARGS__)

constexpr ObjectModelArrayTableEntry HangprinterKinematics::objectModelArrayTable[] =
{
	// 0. Coordinates of one anchor
	{
		nullptr,					// no lock needed
		[] (const ObjectModel *self, const ObjectExplorationContext&) noexcept -> size_t { return 3; },
		[] (const ObjectModel *self, ObjectExplorationContext& context) noexcept -> ExpressionValue { return ExpressionValue(((const HangprinterKinematics *)self)->anchors[context.GetIndex(1)][context.GetLastIndex()], 1); }
	},
	// 1. Anchors
	{
		nullptr,					// no lock needed
		[] (const ObjectModel *self, const ObjectExplorationContext&) noexcept -> size_t { return HANGPRINTER_MAX_ANCHORS; },
		[] (const ObjectModel *self, ObjectExplorationContext& context) noexcept -> ExpressionValue { return ExpressionValue(self, 0, true); }
	},
	// 2. Spool coil counts per anchor
	{
		nullptr,					// no lock needed
		[] (const ObjectModel *self, const ObjectExplorationContext&) noexcept -> size_t { return ((const HangprinterKinematics *)self)->numAnchors; },
		[] (const ObjectModel *self, ObjectExplorationContext& context) noexcept -> ExpressionValue {
			const auto *hk = (const HangprinterKinematics *)self;
			const size_t idx = context.GetLastIndex();
			return ExpressionValue((int32_t)((idx < (size_t)HP_PHYSICS_MAX_AXES) ? hk->executedState.spool[idx].count : 0u));
		}
	},
	// 3. Spool storage correction (rest_mm - enc_mm) per anchor in mm
	{
		nullptr,					// no lock needed
		[] (const ObjectModel *self, const ObjectExplorationContext&) noexcept -> size_t { return ((const HangprinterKinematics *)self)->numAnchors; },
		[] (const ObjectModel *self, ObjectExplorationContext& context) noexcept -> ExpressionValue {
			const auto *hk = (const HangprinterKinematics *)self;
			const size_t idx = context.GetLastIndex();
			const float corr = (idx < (size_t)HP_PHYSICS_MAX_AXES)
				? (float)(hk->executedState.spool[idx].rest_mm - hk->executedState.spool[idx].enc_mm)
				: 0.0F;
			return ExpressionValue(corr, 4);
		}
	},
	// 4. L3 series structural compliance per anchor in mm/N
	{
		nullptr,					// no lock needed
		[] (const ObjectModel *self, const ObjectExplorationContext&) noexcept -> size_t { return ((const HangprinterKinematics *)self)->numAnchors; },
		[] (const ObjectModel *self, ObjectExplorationContext& context) noexcept -> ExpressionValue {
			const auto *hk = (const HangprinterKinematics *)self;
			const size_t idx = context.GetLastIndex();
			const float val = (idx < HANGPRINTER_MAX_ANCHORS) ? hk->structuralCompliance[idx] : 0.0F;
			return ExpressionValue(val, 6);
		}
	}
};

constexpr size_t NumArrayTableEntriesInParents = 0;			// RoundbetKinematics and its parent class Kinematics have no array table entries

DEFINE_GET_OBJECT_MODEL_ARRAY_TABLE_WITH_PARENT(HangprinterKinematics, RoundBedKinematics, NumArrayTableEntriesInParents)

constexpr ObjectModelTableEntry HangprinterKinematics::objectModelTable[] =
{
	// Within each group, these entries must be in alphabetical order
	// 0. kinematics members
	{ "anchors",			OBJECT_MODEL_FUNC_ARRAY(NumArrayTableEntriesInParents + 1), ObjectModelEntryFlags::none },
	{ "printRadius",		OBJECT_MODEL_FUNC(self->printRadius, 1), 					ObjectModelEntryFlags::none },
	{ "spoolCoils",			OBJECT_MODEL_FUNC_ARRAY(NumArrayTableEntriesInParents + 2), ObjectModelEntryFlags::live },
	{ "spoolCorrection",	OBJECT_MODEL_FUNC_ARRAY(NumArrayTableEntriesInParents + 3), ObjectModelEntryFlags::live },
	{ "spoolUncertain",		OBJECT_MODEL_FUNC((self->executedState.active_flags & (uint32_t)HP_PHYSICS_FLAG_UNCERTAIN) != 0), ObjectModelEntryFlags::live },
	{ "structuralCompliance", OBJECT_MODEL_FUNC_ARRAY(NumArrayTableEntriesInParents + 4), ObjectModelEntryFlags::none },
};

constexpr uint8_t HangprinterKinematics::objectModelTableDescriptor[] = { 1, 6 };

DEFINE_GET_OBJECT_MODEL_TABLE_WITH_PARENT(HangprinterKinematics, RoundBedKinematics)

// Constructor
Kinematics::KinematicsTypeDescriptor hangprinterKinematicsDescriptor(HangprinterKinematics::Create);

/*static*/ Kinematics *_ecv_from _ecv_null HangprinterKinematics::Create(const char *_ecv_array _ecv_null name, int legacyNumber) noexcept
{
	if (MatchesLegacyType(name, legacyNumber, KinematicsType::hangprinter))
	{
		return new HangprinterKinematics();
	}
	return nullptr;
}

HangprinterKinematics::HangprinterKinematics() noexcept
	: RoundBedKinematics(KinematicsType::hangprinter, SegmentationType(true, true, true))
{
	Init(true);
}

void HangprinterKinematics::Init(bool initializePhysicalState) noexcept
{
	const size_t oldNumAnchors = numAnchors;
	const bool oldTracked = IsSpoolHistoryTracked();
	flexChangePending = false;
	/* Naive buildup factor calculation (assumes cylindrical, straight line)
	 * line diameter: 0.5 mm
	 * spool height: 8.0 mm
	 * (line_cross_section_area)/(height*pi): ((0.5/2)*(0.5/2)*pi)/(8.0*pi) = 0.0078 mm
	 * Default buildup factor for 0.50 mm FireLine: 0.0078
	 * Default buildup factor for 0.39 mm FireLine: 0.00475
	 * In practice you might want to compensate a bit more or a bit less */
	constexpr float DefaultSpoolBuildupFactor = 0.007;
	/* Measure and set spool radii with M669 to achieve better accuracy */
	constexpr float DefaultSpoolRadii[HANGPRINTER_MAX_ANCHORS] = { 75.0, 75.0, 75.0, 75.0, 75.0}; // HP4 default
	/* If axis runs lines back through pulley system, set mechanical advantage accordingly with M669 */
	constexpr uint32_t DefaultMechanicalAdvantage[HANGPRINTER_MAX_ANCHORS] = { 2, 2, 2, 2, 4}; // HP4 default
	constexpr uint32_t DefaultLinesPerSpool[HANGPRINTER_MAX_ANCHORS] = { 1, 1, 1, 1, 1}; // HP4 default
	/* Parallel lines pulling the mover in each anchor direction. They share the flex compensation force. */
	constexpr uint32_t DefaultLinesPerAxis[HANGPRINTER_MAX_ANCHORS] = { 1, 1, 1, 1, 1, 1, 1, 1 };
	constexpr uint32_t DefaultMotorGearTeeth[HANGPRINTER_MAX_ANCHORS] = {  20,  20,  20,  20,  20}; // HP4 default
	constexpr uint32_t DefaultSpoolGearTeeth[HANGPRINTER_MAX_ANCHORS] = { 255, 255, 255, 255, 255}; // HP4 default
	constexpr uint32_t DefaultFullStepsPerMotorRev[HANGPRINTER_MAX_ANCHORS] = { 25, 25, 25, 25, 25};
	constexpr float DefaultMoverWeight_kg = 0.0F;
	constexpr float DefaultSpringKPerUnitLength = 20000.0F; // Garda 1.1 is somewhere in the range [20000, 100000]
	constexpr float DefaultMinForce_Newton[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	constexpr float DefaultMaxForce_Newton[HANGPRINTER_MAX_ANCHORS] = { 70.0F, 70.0F, 70.0F, 70.0F, 70.0F };
	constexpr float DefaultGuyWireLengths[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	constexpr float DefaultTorqueConstants[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	constexpr float DefaultAnchors[HANGPRINTER_MAX_ANCHORS][3] =
		{{    0.0, -2000.0, -100.0},
		 { 2000.0,  1000.0, -100.0},
		 {-2000.0,  1000.0, -100.0},
		 {    0.0,     0.0, 3000.0},
		 {    0.0,     0.0,    0.0},
		 {    0.0,     0.0,    0.0},
		 {    0.0,     0.0,    0.0},
		 {    0.0,     0.0,    0.0}};
	constexpr float DefaultPrintRadius = 1500.0;

	ARRAY_INIT(anchors, DefaultAnchors);
	anchorMode = HangprinterAnchorMode::None;
	numAnchors = DefaultNumAnchors;
	printRadius = DefaultPrintRadius;
	spoolBuildupFactor = DefaultSpoolBuildupFactor;
	spoolFlattening = 0.0F;
	strainedSpoolStorage = false;
	ARRAY_INIT(spoolRadii, DefaultSpoolRadii);
	ARRAY_INIT(mechanicalAdvantage, DefaultMechanicalAdvantage);
	ARRAY_INIT(linesPerSpool, DefaultLinesPerSpool);
	ARRAY_INIT(linesPerAxis, DefaultLinesPerAxis);
	ARRAY_INIT(motorGearTeeth, DefaultMotorGearTeeth);
	ARRAY_INIT(spoolGearTeeth, DefaultSpoolGearTeeth);
	ARRAY_INIT(fullStepsPerMotorRev, DefaultFullStepsPerMotorRev);
	moverWeight_kg = DefaultMoverWeight_kg;
	springKPerUnitLength = DefaultSpringKPerUnitLength;
	ARRAY_INIT(minForce_Newton, DefaultMinForce_Newton);
	ARRAY_INIT(maxForce_Newton, DefaultMaxForce_Newton);
	ARRAY_INIT(guyWireLengths, DefaultGuyWireLengths);
	for (size_t i = 0; i < HANGPRINTER_MAX_ANCHORS; ++i)
	{
		attachments[i][X_AXIS] = attachments[i][Y_AXIS] = attachments[i][Z_AXIS] = 0.0F;
		swivelAxes[i][X_AXIS] = swivelAxes[i][Y_AXIS] = swivelAxes[i][Z_AXIS] = 0.0F;
		pulleyRadii[i] = 0.0F;
		homeTension[i] = 0.0F;
		initialStorageTension[i] = 0.0F;
		structuralCompliance[i] = 0.0F;
	}
	strainTuningHeight = 0.0F;
	ARRAY_INIT(torqueConstants, DefaultTorqueConstants);

	Recalc();
	if (initializePhysicalState)
	{
		ResetPhysicsStatesToOrigin(true);
	}
	else
	{
		ApplyParameterChangeToPhysicsStates(oldNumAnchors, oldTracked, true, true);
	}
}

bool HangprinterKinematics::HasStructuralCompliance() const noexcept
{
	for (size_t i = 0; i < numAnchors; ++i)
	{
		if (structuralCompliance[i] > 0.0F)
		{
			return true;
		}
	}
	return false;
}

bool HangprinterKinematics::HasSpanCompliance() const noexcept
{
	return (springKPerUnitLength > 0.0F) || HasStructuralCompliance();
}

bool HangprinterKinematics::HasSpoolPhysicsConfigured() const noexcept
{
	return (spoolFlattening > 0.0F || strainedSpoolStorage)
		&& fabsf(spoolBuildupFactor) <= 1.0e-12F
		&& springKPerUnitLength > 0.0F;
}

bool HangprinterKinematics::IsSpoolHistoryTracked() const noexcept
{
	return HasSpoolPhysicsConfigured();
}

bool HangprinterKinematics::IsSpoolHistoryCompensated() const noexcept
{
	return flexEnabled && HasSpoolPhysicsConfigured();
}

bool HangprinterKinematics::IsSpoolHistoryActive() const noexcept
{
	return IsSpoolHistoryCompensated();
}

bool HangprinterKinematics::ValidPhysicsState(const hp_physics_state& state) const noexcept
{
	if (numAnchors > (size_t)HP_PHYSICS_MAX_AXES || state.num_axes != (uint16_t)numAnchors)
	{
		return false;
	}
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const auto& sp = state.spool[i];
		if (!std::isfinite(sp.enc_mm) || !std::isfinite(sp.rest_mm)
			|| !std::isfinite(sp.rho_init) || !std::isfinite(sp.omr_init)
			|| !(sp.rho_init > 0.0) || sp.omr_init < 0.0 || sp.omr_init > HP_SPOOL_MAX_OMR
			|| sp.count > (uint16_t)HP_SPOOL_MAX_COILS)
		{
			return false;
		}
		for (uint16_t c = 0u; c < sp.count; ++c)
		{
			const double g = (double)sp.coils[c].geom_mm;
			const double d = (double)sp.coils[c].deficit_mm;
			if (!std::isfinite(g) || !std::isfinite(d) || g < 0.0 || d < 0.0
				|| (g == 0.0 && d > 0.0) || d > g * HP_SPOOL_MAX_OMR + 1e-6)
			{
				return false;
			}
		}
	}
	return true;
}

void HangprinterKinematics::ComputeInitialStorageOmr(double omr0[HANGPRINTER_MAX_ANCHORS]) const noexcept
{
	for (size_t i = 0; i < (size_t)HP_PHYSICS_MAX_AXES; ++i)
	{
		if (HasSpoolPhysicsConfigured() && i < numAnchors)
		{
			const double omr = hp_spool_axis_omr((double)initialStorageTension[i], (double)mechanicalAdvantage[i],
												 (double)linesPerAxis[i], (double)spoolRadii[i],
												 (double)spoolFlattening, strainedSpoolStorage ? 1 : 0,
												 (double)springKPerUnitLength);
			omr0[i] = std::isfinite(omr) ? hp_spool_clamp_omr(omr) : 0.0;
		}
		else
		{
			omr0[i] = 0.0;
		}
	}
}

hp_physics_state HangprinterKinematics::MakeHomePhysicsState(uint32_t generation, bool uncertain) const noexcept
{
	hp_physics_state st{};
	double omr0[HANGPRINTER_MAX_ANCHORS] = {};
	ComputeInitialStorageOmr(omr0);
	uint32_t flags = IsSpoolHistoryTracked() ? (uint32_t)HP_PHYSICS_FLAG_SPOOL_HISTORY : 0u;
	if (uncertain)
	{
		flags |= (uint32_t)HP_PHYSICS_FLAG_UNCERTAIN;
	}
	hp_physics_state_init_home(&st, (uint16_t)numAnchors, flags, omr0, generation);
	return st;
}

void HangprinterKinematics::ResetPhysicsStatesToOrigin(bool uncertain) noexcept
{
	++physicsGeneration;
	if (physicsGeneration == 0u)
	{
		physicsGeneration = 1u;
	}
	executedState = MakeHomePhysicsState(physicsGeneration, uncertain);
	plannedState = executedState;
	executedHasMotion = false;
	plannedHasMotion = false;
	tunedFloorAxes = 0u;										// all the rope on the drums is at the baseline, or uncertain anyway
}

bool HangprinterKinematics::HasAccumulatedPhysicalHistory(const hp_physics_state& state, bool hasMotion) const noexcept
{
	if (hasMotion)
	{
		return true;
	}
	const size_t limit = min<size_t>((size_t)state.num_axes, (size_t)HP_PHYSICS_MAX_AXES);
	for (size_t i = 0; i < limit; ++i)
	{
		if (state.spool[i].count > 0u || fabsf((float)(state.spool[i].enc_mm - state.spool[i].rest_mm)) > 1.0e-6F)
		{
			return true;
		}
	}
	return false;
}

void HangprinterKinematics::SyncSinglePhysicsStateFlags(hp_physics_state& st, size_t oldNumAxes) const noexcept
{
	const int tracked = IsSpoolHistoryTracked() ? 1 : 0;
	double omr0[HANGPRINTER_MAX_ANCHORS] = {};
	ComputeInitialStorageOmr(omr0);
	const uint16_t clampedOld = (uint16_t)min<size_t>(oldNumAxes, (size_t)HP_PHYSICS_MAX_AXES);
	const uint16_t clampedNew = (uint16_t)min<size_t>(numAnchors, (size_t)HP_PHYSICS_MAX_AXES);
	const bool keepUncertain = (st.active_flags & (uint32_t)HP_PHYSICS_FLAG_UNCERTAIN) != 0u;
	st.num_axes = clampedNew;
	for (uint16_t i = clampedOld; i < clampedNew; ++i)
	{
		hp_spool_axis_init(&st.spool[i], omr0[i], tracked);
		if (keepUncertain)
		{
			hp_spool_mark_uncertain(&st.spool[i], 1);
		}
	}
	hp_physics_state_set_spool_active(&st, tracked);
	for (uint16_t i = 0u; i < clampedNew; ++i)
	{
		st.spool[i].omr_init = omr0[i];
		st.spool[i].rho_init = 1.0 - omr0[i];
	}
}

void HangprinterKinematics::SyncPhysicsActiveFlags() noexcept
{
	SyncSinglePhysicsStateFlags(plannedState, (size_t)plannedState.num_axes);
	if (!reprap.GetMove().IsSimulating())
	{
		SyncSinglePhysicsStateFlags(executedState, (size_t)executedState.num_axes);
	}
}

void HangprinterKinematics::ApplyParameterChangeToPhysicsStates(size_t oldNumAnchors, bool oldTracked,
																bool storageLawChanged, bool stepScaleChanged) noexcept
{
	const bool newTracked = IsSpoolHistoryTracked();
	const bool invalidatesStorage = storageLawChanged || stepScaleChanged
		|| (oldNumAnchors != numAnchors) || (oldTracked != newTracked);

	auto updateState = [&](hp_physics_state& st, bool hasMotion) noexcept
	{
		const bool hadHistory = HasAccumulatedPhysicalHistory(st, hasMotion);
		SyncSinglePhysicsStateFlags(st, oldNumAnchors);
		if (invalidatesStorage && hadHistory)
		{
			hp_physics_state_set_uncertain(&st, 1);
		}
	};

	updateState(plannedState, plannedHasMotion);
	if (!reprap.GetMove().IsSimulating())
	{
		updateState(executedState, executedHasMotion);
	}
}

bool HangprinterKinematics::ApplyMotorCommit(hp_physics_state& state, const int32_t motorPos[],
											 const hp_physics_move_transition& transition) const noexcept
{
	if (!transition.valid || transition.generation != state.generation)
	{
		return false;
	}
	double encMm[HANGPRINTER_MAX_ANCHORS] = {};
	const size_t limit = min<size_t>(numAnchors, min<size_t>((size_t)transition.num_axes, (size_t)HP_PHYSICS_MAX_AXES));
	bool moved = false;
	for (size_t i = 0; i < limit; ++i)
	{
		encMm[i] = (double)MotorStepsToRelativePayout(motorPos[i], i);
		if (!std::isfinite(state.spool[i].enc_mm) || fabs(encMm[i] - state.spool[i].enc_mm) > 1.0e-12)
		{
			moved = true;
		}
	}
	bool belowTuning = false;
	if ((transition.active_flags & (uint32_t)HP_PHYSICS_FLAG_SPOOL_HISTORY) != 0u)
	{
		hp_physics_state_set_spool_active(&state, 1);
		for (size_t i = 0; i < limit; ++i)
		{
			belowTuning = PaysBelowTuning(state.spool[i], i, encMm[i]) || belowTuning;
		}
	}
	(void)hp_physics_state_commit_enc(&state, encMm, &transition);
	if (belowTuning)
	{
		hp_physics_state_set_uncertain(&state, 1);
	}
	hp_physics_state_set_spool_active(&state, IsSpoolHistoryTracked() ? 1 : 0);
	return moved;
}

// Would moving this axis to targetEnc pay out more than the coils that the last strain storage tuning wound? Below them the
// rope's history is unknown. Once the stack is used up, any payout is too much.
// Until G28 ends, the tuning may still let a line out further: the rope that it winds in again on the way back is known,
// and the floor moves with it.
bool HangprinterKinematics::PaysBelowTuning(const hp_spool_axis_state& spool, size_t axis, double targetEnc) const noexcept
{
	if (strainTuningPending || (tunedFloorAxes & (1u << axis)) == 0u || !std::isfinite(targetEnc))
	{
		return false;
	}
	const double ahead = targetEnc - spool.enc_mm;
	if (!(ahead > 0.0))
	{
		return false;
	}
	if (spool.count == 0u)
	{
		return true;
	}
	double known = 0.0;
	for (uint16_t k = 0u; k < spool.count && k < (uint16_t)HP_SPOOL_MAX_COILS; ++k)
	{
		known += (double)spool.coils[k].geom_mm;
	}
	return ahead > known + 1.0e-6 * (1.0 + known);
}

static inline float hyp3(float const a[3], float const b[3]) {
	return fastSqrtf(fsquare(a[2] - b[2]) + fsquare(a[1] - b[1]) + fsquare(a[0] - b[0]));
}

static inline float norm(float const a[3]) {
	return fastSqrtf(fsquare(a[2]) + fsquare(a[1]) + fsquare(a[0]));
}

template<typename T>
static bool ArraysEqual(const T a[], const T b[], size_t count) noexcept
{
	for (size_t i = 0; i < count; ++i)
	{
		if (a[i] != b[i])
		{
			return false;
		}
	}
	return true;
}

// Recalculate the derived parameters
void HangprinterKinematics::Recalc() noexcept
{
	printRadiusSquared = fsquare(printRadius);

	// This is the difference between a "line length" and a "line position"
	// "line length" == ("line position" + "line length in origin")
	float attachmentRadiusSq = 0.0F;
	const float origin[3] = { 0.0F, 0.0F, 0.0F };
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const float axisLength = norm(swivelAxes[i]);
		if (axisLength > 0.0F)
		{
			for (size_t j = 0; j < 3; ++j)
			{
				swivelAxes[i][j] /= axisLength;
			}
		}
		float exit[3];
		distancesOrigin[i] = LineLength(origin, i, exit);
		attachmentRadiusSq += fsquare(norm(attachments[i]));
	}
	bool homeTensionSet = false;
	for (size_t i = 0; i < numAnchors; ++i)
	{
		homeTensionSet = homeTensionSet || homeTension[i] > 0.0F;
	}
	if (homeTensionSet || !homeForceFromHoming)
	{
		homeForceFromHoming = false;
		memcpyf(homeForce, homeTension, HANGPRINTER_MAX_ANCHORS);
	}
	UpdateHomeFlex();
	invAttachmentRadius = (attachmentRadiusSq > 1.0e-9F) ? fastSqrtf((float)numAnchors / attachmentRadiusSq) : 0.0F;

	//// Line buildup compensation
	float stepsPerUnitTimesRTmp[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
	Move& move = reprap.GetMove();								 // No const because we want to set drive steps per unit
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const uint8_t driver = move.GetAxisDriversConfig(i).driverNumbers[0].localDriver; // Only supports single driver
		bool dummy;
		stepsPerUnitTimesRTmp[i] =
			(
				(float)(mechanicalAdvantage[i])
				* fullStepsPerMotorRev[i]
				* move.GetMicrostepping(driver, dummy)
				* spoolGearTeeth[i]
			)
			/ (2.0 * Pi * motorGearTeeth[i]);

		const float stepsPerMmThisAxis = stepsPerUnitTimesRTmp[i] / spoolRadii[i];
		stepsPerMmAtOrigin[i] = stepsPerMmThisAxis;

		const float k2Val = -(float)(mechanicalAdvantage[i] * linesPerSpool[i]) * spoolBuildupFactor;
		if (fabsf(k2Val) <= 1.0e-9F)
		{
			k2[i] = 0.0F;
			k0[i] = 0.0F;
			useConstantSpoolModel[i] = true;
		}
		else
		{
			k2[i] = k2Val;
			k0[i] = 2.0 * stepsPerUnitTimesRTmp[i] / k2Val;
			useConstantSpoolModel[i] = false;
		}

		spoolRadiiSq[i] = spoolRadii[i] * spoolRadii[i];

		// Calculate the steps per unit that is correct at the origin
		move.SetDriveStepsPerMm(i, stepsPerMmThisAxis, 0);
	}

#if HANGPRINTER_DUAL_CAN
	// Setting and reading of forces.
	ReadODrive3AxisForce({}, StringRef(nullptr, 0), torqueConstants, mechanicalAdvantage, spoolGearTeeth, motorGearTeeth, spoolRadii);
	SetODrive3TorqueMode({}, 0.0F, StringRef(nullptr, 0), mechanicalAdvantage, spoolGearTeeth, motorGearTeeth, spoolRadii);
#endif
}

void HangprinterKinematics::UpdateHomeFlex() noexcept
{
	for (size_t i = 0; i < numAnchors; ++i)
	{
		homeFlex[i] = hp_total_span_extension(homeForce[i], SpringK(distancesOrigin[i] * mechanicalAdvantage[i] + guyWireLengths[i]),
			mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i]);
	}
}

// Set the parameters from a M665, M666 or M669 command
// Return true if we changed any parameters that affect the geometry. Set 'error' true if there was an error, otherwise leave it alone.
bool HangprinterKinematics::Configure(unsigned int mCode, GCodeBuffer& gb, const StringRef& reply, bool& error) THROWS(GCodeException) /*override*/
{
	bool requiresRehome = false;
	if (mCode == 669)
	{
		bool seen = false;
		const bool seenNonGeometry = TryConfigureSegmentation(gb);
		const size_t oldNumAnchors = numAnchors;
		const bool oldTracked = IsSpoolHistoryTracked();
		const float oldPrintRadius = printRadius;
		float oldAnchors[HANGPRINTER_MAX_ANCHORS][3];
		float oldPulleyRadii[HANGPRINTER_MAX_ANCHORS];
		float oldSwivelAxes[HANGPRINTER_MAX_ANCHORS][3];
		memcpyf(oldAnchors[0], anchors[0], 3 * HANGPRINTER_MAX_ANCHORS);
		memcpyf(oldPulleyRadii, pulleyRadii, HANGPRINTER_MAX_ANCHORS);
		memcpyf(oldSwivelAxes[0], swivelAxes[0], 3 * HANGPRINTER_MAX_ANCHORS);

		// Parse with the new anchor count, and only make it live once everything parsed
		size_t anchorCount = numAnchors;
		if (gb.Seen('N'))
		{
			const auto count = gb.GetUIValue();
            if (count < 3 || count > HANGPRINTER_MAX_ANCHORS
                || (anchorMode == HangprinterAnchorMode::CubeCorner && count != 8)) {
                reply.copy("Anchor count must be 3..8; CubeCorner requires exactly 8");
                error = true;
                return false;
            }
            anchorCount = count;
			seen = true;
		}
		// Validate swivel pulleys before changing the live geometry
		float radii[HANGPRINTER_MAX_ANCHORS], axes[HANGPRINTER_MAX_ANCHORS][3];
		memcpyf(radii, pulleyRadii, HANGPRINTER_MAX_ANCHORS);
		memcpyf(axes[0], swivelAxes[0], 3 * HANGPRINTER_MAX_ANCHORS);
		bool swivelSeen = false;
		gb.TryGetFloatArray('R', anchorCount, radii, swivelSeen);
		gb.TryGetFloatArray('V', 3 * anchorCount, axes[0], swivelSeen);
		for (size_t i = 0; swivelSeen && i < anchorCount; ++i)
		{
			if (radii[i] > 0.0F && !(norm(axes[i]) > 0.0F))
			{
				reply.printf("Swivel pulley %c needs a nonzero V axis; give R and V together", ANCHOR_CHARS[i]);
				error = true;
				return false;
			}
		}
		seen = seen || swivelSeen;
		float newAnchors[HANGPRINTER_MAX_ANCHORS][3];
		memcpyf(newAnchors[0], anchors[0], 3 * HANGPRINTER_MAX_ANCHORS);
		for (size_t i = 0; i < anchorCount; ++i)
		{
			gb.TryGetFloatArray(ANCHOR_CHARS[i], 3, newAnchors[i], seen);
		}
		float newPrintRadius = printRadius;
		if (gb.Seen('P'))
		{
			newPrintRadius = gb.GetPositiveFValue();
			seen = true;
		}
		bool swivelChanged = false;
		if (swivelSeen)
		{
			for (size_t i = 0; i < anchorCount; ++i)
			{
				const float axisLength = norm(axes[i]);
				float unit[3] = { axes[i][0], axes[i][1], axes[i][2] };
				if (axisLength > 0.0F)
				{
					for (size_t j = 0; j < 3; ++j)
					{
						unit[j] /= axisLength;
					}
				}
				if (radii[i] != oldPulleyRadii[i] || !ArraysEqual(unit, oldSwivelAxes[i], 3))
				{
					swivelChanged = true;
				}
			}
		}
		const bool numAnchorsChanged = (anchorCount != oldNumAnchors);
		const bool anchorsChanged = !ArraysEqual(&oldAnchors[0][0], &newAnchors[0][0], 3 * anchorCount);
		const bool printRadiusChanged = (newPrintRadius != oldPrintRadius);
		const bool geomValuesChanged = numAnchorsChanged || anchorsChanged || swivelChanged || printRadiusChanged;

		numAnchors = anchorCount;
		memcpyf(anchors[0], newAnchors[0], 3 * HANGPRINTER_MAX_ANCHORS);
		if (swivelSeen)
		{
			memcpyf(pulleyRadii, radii, HANGPRINTER_MAX_ANCHORS);
			memcpyf(swivelAxes[0], axes[0], 3 * HANGPRINTER_MAX_ANCHORS);
		}
		printRadius = newPrintRadius;

		if (seen)
		{
			flexChangePending = false;
			requiresRehome = true;
			if (geomValuesChanged)
			{
				Recalc();
				ApplyParameterChangeToPhysicsStates(oldNumAnchors, oldTracked, false, false);
			}
		}
		else if (!seenNonGeometry && !gb.Seen('K'))
		{
			Kinematics::Configure(mCode, gb, reply, error);
			for (size_t i = 0; i < numAnchors; ++i)
			{
				reply.lcatf("%c:%.2f, %.2f, %.2f",
					    ANCHOR_CHARS[i], (double)anchors[i][X_AXIS], (double)anchors[i][Y_AXIS], (double)anchors[i][Z_AXIS]);
			}
			reply.lcatf("P:Print radius: %.1f", (double)printRadius);
			reply.lcatf("R%.1f", (double)pulleyRadii[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.1f", (double)pulleyRadii[i]);
			}
			reply.catf(" V%.2f:%.2f:%.2f", (double)swivelAxes[0][X_AXIS], (double)swivelAxes[0][Y_AXIS], (double)swivelAxes[0][Z_AXIS]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.2f:%.2f:%.2f", (double)swivelAxes[i][X_AXIS], (double)swivelAxes[i][Y_AXIS], (double)swivelAxes[i][Z_AXIS]);
			}
		}
	}
	else if (mCode == 666)
	{
		const int8_t commandFraction = gb.GetCommandFraction();
		if (commandFraction == 1)
		{
			const size_t nA = numAnchors;
			const bool oldTracked = IsSpoolHistoryTracked();
			float newStructuralCompliance[HANGPRINTER_MAX_ANCHORS];
			memcpyf(newStructuralCompliance, structuralCompliance, nA);
			bool complianceSeen = false;
			gb.TryGetFloatArray('C', numAnchors, newStructuralCompliance, complianceSeen);
			if (complianceSeen)
			{
				for (size_t i = 0; i < numAnchors; ++i)
				{
					if (!std::isfinite(newStructuralCompliance[i]) || newStructuralCompliance[i] < 0.0F)
					{
						reply.copy("Structural compliance C must be finite and >= 0");
						error = true;
						return false;
					}
				}
				const bool complianceChanged = !ArraysEqual(structuralCompliance, newStructuralCompliance, nA);
				memcpyf(structuralCompliance, newStructuralCompliance, nA);
				if (complianceChanged)
				{
					Recalc();
					// L3 structural compliance acts in series with the span and never enters S4 drum storage;
					// preserve wound coils and uncertainty (storageLawChanged = false).
					ApplyParameterChangeToPhysicsStates(nA, oldTracked, false, false);
				}
				flexChangePending = false;
				requiresRehome = true;
			}
			else
			{
				reply.printf("M666.1 C%.6f", (double)structuralCompliance[0]);
				for (size_t i = 1; i < numAnchors; ++i)
				{
					reply.catf(":%.6f", (double)structuralCompliance[i]);
				}
			}
			return requiresRehome;
		}
		else if (commandFraction == 2)
		{
			// Strain storage tuning: how high G28 lifts the nozzle after the search, to wind more of the lower lines at a known pull
			bool heightSeen = false;
			float newHeight = strainTuningHeight;
			gb.TryGetFValue('H', newHeight, heightSeen);
			if (!heightSeen)
			{
				reply.printf("M666.2 H%.1f", (double)strainTuningHeight);
			}
			else if (!std::isfinite(newHeight) || newHeight < 0.0F)
			{
				reply.copy("Strain storage tuning height H must be finite and >= 0");
				error = true;
			}
			else
			{
				strainTuningHeight = newHeight;
			}
			return false;
		}
		else if (commandFraction > 2)
		{
			reply.printf("Unsupported M666.%d subcommand", (int)commandFraction);
			error = true;
			return false;
		}
		const bool oldFlexEnabled = flexEnabled;
		const FlexAlgorithm oldFlexAlgorithm = flexAlgorithm;
		float oldPosition[MaxAxes] = { 0.0F };
		bool oldPositionKnown = false;
		if (gb.Seen('F') || gb.Seen('D'))
		{
			// M666 has already locked movement and reached standstill using the old model.
			oldPositionKnown = reprap.GetMove().GetCurrentMachinePosition(oldPosition, gb.GetActiveQueueNumber());
			if (!oldPositionKnown)
			{
				reprap.GetGCodes().SetPositionUnknown();
			}
		}

		const size_t nA = numAnchors;
		const bool oldTracked = IsSpoolHistoryTracked();
		const HangprinterAnchorMode oldAnchorMode = anchorMode;
		// The stretch that is in the lines now stays there until the next move, whatever the new parameters say
		float oldStretch[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
		const bool stretchHeld = plannedStretchApplied && !heldStretchKnown
								&& (oldPositionKnown || reprap.GetMove().GetCurrentMachinePosition(oldPosition, gb.GetActiveQueueNumber()));
		if (stretchHeld)
		{
			PayoutCorrections(oldPosition, oldStretch, nullptr, &plannedState);
			for (size_t i = 0; i < numAnchors; ++i)
			{
				oldStretch[i] = homeFlex[i] - oldStretch[i];
			}
		}
		else if (tightenedByHoming && !plannedStretchApplied)
		{
			memcpyf(oldStretch, homeFlex, HANGPRINTER_MAX_ANCHORS);
		}
		const float oldSpoolBuildupFactor = spoolBuildupFactor;
		const float oldSpoolFlattening = spoolFlattening;
		const bool oldStrainedSpoolStorage = strainedSpoolStorage;
		const float oldSpringKPerUnitLength = springKPerUnitLength;
		const float oldMoverWeight_kg = moverWeight_kg;
		const bool oldIgnoreGravity = ignoreGravity;
		const bool oldIgnorePretension = ignorePretension;
		float oldSpoolRadii[HANGPRINTER_MAX_ANCHORS], oldMinForce[HANGPRINTER_MAX_ANCHORS], oldMaxForce[HANGPRINTER_MAX_ANCHORS];
		float oldGuyWire[HANGPRINTER_MAX_ANCHORS], oldTorque[HANGPRINTER_MAX_ANCHORS], oldHomeTension[HANGPRINTER_MAX_ANCHORS];
		float oldInitialStorageTension[HANGPRINTER_MAX_ANCHORS];
		float oldAttachments[HANGPRINTER_MAX_ANCHORS][3];
		uint32_t oldMA[HANGPRINTER_MAX_ANCHORS], oldLinesPerSpool[HANGPRINTER_MAX_ANCHORS], oldLinesPerAxis[HANGPRINTER_MAX_ANCHORS];
		uint32_t oldMotorGear[HANGPRINTER_MAX_ANCHORS], oldSpoolGear[HANGPRINTER_MAX_ANCHORS], oldFullSteps[HANGPRINTER_MAX_ANCHORS];
		memcpyf(oldSpoolRadii, spoolRadii, nA);
		memcpyf(oldMinForce, minForce_Newton, nA);
		memcpyf(oldMaxForce, maxForce_Newton, nA);
		memcpyf(oldGuyWire, guyWireLengths, nA);
		memcpyf(oldTorque, torqueConstants, nA);
		memcpyf(oldHomeTension, homeTension, nA);
		memcpyf(oldInitialStorageTension, initialStorageTension, nA);
		memcpyf(oldAttachments[0], attachments[0], 3 * nA);
		memcpy(oldMA, mechanicalAdvantage, nA * sizeof(uint32_t));
		memcpy(oldLinesPerSpool, linesPerSpool, nA * sizeof(uint32_t));
		memcpy(oldLinesPerAxis, linesPerAxis, nA * sizeof(uint32_t));
		memcpy(oldMotorGear, motorGearTeeth, nA * sizeof(uint32_t));
		memcpy(oldSpoolGear, spoolGearTeeth, nA * sizeof(uint32_t));
		memcpy(oldFullSteps, fullStepsPerMotorRev, nA * sizeof(uint32_t));

		bool geometryParamSeen = false;
		bool seenFlexParam = false;
		// Buildup is a different spool model. Validate Q, K and V together before changing anything.
		float newSpoolBuildupFactor = spoolBuildupFactor;
		float newSpoolFlattening = spoolFlattening;
		float newStrainedSpoolStorage = strainedSpoolStorage ? 1.0F : 0.0F;
		float newSpringKPerUnitLength = springKPerUnitLength;
		bool spoolModelSeen = false;
		bool springSeen = false;
		gb.TryGetFValue('Q', newSpoolBuildupFactor, spoolModelSeen);
		gb.TryGetFValue('K', newSpoolFlattening, spoolModelSeen);
		gb.TryGetFValue('V', newStrainedSpoolStorage, spoolModelSeen);
		gb.TryGetFValue('S', newSpringKPerUnitLength, springSeen);
		const bool spoolStorage = newSpoolFlattening != 0.0F || newStrainedSpoolStorage != 0.0F;
		if ((spoolModelSeen || springSeen)
			&& (!std::isfinite(newSpoolFlattening) || newSpoolFlattening < 0.0F
				|| (newStrainedSpoolStorage != 0.0F && newStrainedSpoolStorage != 1.0F)
				|| (newSpoolBuildupFactor != 0.0F && spoolStorage)
				|| (spoolStorage && !(newSpringKPerUnitLength > 0.0F && std::isfinite(newSpringKPerUnitLength)))))
		{
			reply.copy("Spool buildup Q cannot be combined with flattening K or strained storage V. Use K >= 0, V0 or V1,"
				" and with K or V a positive, finite S");
			error = true;
			return false;
		}
		float newInitialStorageTension[HANGPRINTER_MAX_ANCHORS];
		memcpyf(newInitialStorageTension, initialStorageTension, nA);
		bool initialStorageSeen = false;
		gb.TryGetFloatArray('Z', numAnchors, newInitialStorageTension, initialStorageSeen);
		if (initialStorageSeen)
		{
			for (size_t i = 0; i < numAnchors; ++i)
			{
				if (!std::isfinite(newInitialStorageTension[i]) || newInitialStorageTension[i] < 0.0F)
				{
					reply.copy("Initial storage tension Z must be finite and >= 0");
					error = true;
					return false;
				}
			}
		}
		// Parse the remaining values into local copies. A rejected command, including an array with the wrong
		// number of values, must leave every live setting unchanged (as M669 does), so nothing is assigned until
		// the whole command has parsed and validated.
		uint32_t unsignedAnchorMode = (uint32_t)anchorMode;
		if (gb.TryGetUIValue('A', unsignedAnchorMode, geometryParamSeen)
			&& (unsignedAnchorMode > (uint32_t)HangprinterAnchorMode::CubeCorner
				|| (unsignedAnchorMode == (uint32_t)HangprinterAnchorMode::CubeCorner && numAnchors != 8)))
		{
			reply.copy("Anchor mode must be 0..3; CubeCorner requires exactly 8 anchors");
			error = true;
			return false;
		}
		float newSpoolRadii[HANGPRINTER_MAX_ANCHORS], newMinForce[HANGPRINTER_MAX_ANCHORS], newMaxForce[HANGPRINTER_MAX_ANCHORS];
		float newGuyWire[HANGPRINTER_MAX_ANCHORS], newTorque[HANGPRINTER_MAX_ANCHORS], newHomeTension[HANGPRINTER_MAX_ANCHORS];
		float newAttachments[HANGPRINTER_MAX_ANCHORS][3];
		uint32_t newMA[HANGPRINTER_MAX_ANCHORS], newLinesPerSpool[HANGPRINTER_MAX_ANCHORS], newLinesPerAxis[HANGPRINTER_MAX_ANCHORS];
		uint32_t newMotorGear[HANGPRINTER_MAX_ANCHORS], newSpoolGear[HANGPRINTER_MAX_ANCHORS], newFullSteps[HANGPRINTER_MAX_ANCHORS];
		memcpyf(newSpoolRadii, oldSpoolRadii, nA);
		memcpyf(newMinForce, oldMinForce, nA);
		memcpyf(newMaxForce, oldMaxForce, nA);
		memcpyf(newGuyWire, oldGuyWire, nA);
		memcpyf(newTorque, oldTorque, nA);
		memcpyf(newHomeTension, oldHomeTension, nA);
		memcpyf(newAttachments[0], oldAttachments[0], 3 * nA);
		memcpy(newMA, oldMA, nA * sizeof(uint32_t));
		memcpy(newLinesPerSpool, oldLinesPerSpool, nA * sizeof(uint32_t));
		memcpy(newLinesPerAxis, oldLinesPerAxis, nA * sizeof(uint32_t));
		memcpy(newMotorGear, oldMotorGear, nA * sizeof(uint32_t));
		memcpy(newSpoolGear, oldSpoolGear, nA * sizeof(uint32_t));
		memcpy(newFullSteps, oldFullSteps, nA * sizeof(uint32_t));
		float newMoverWeight_kg = moverWeight_kg;
		bool newIgnoreGravity = ignoreGravity;
		bool newIgnorePretension = ignorePretension;
		gb.TryGetFloatArray('R', nA, newSpoolRadii, geometryParamSeen);
		gb.TryGetUIArray('U', nA, newMA, geometryParamSeen);
		gb.TryGetUIArray('O', nA, newLinesPerSpool, geometryParamSeen);
		gb.TryGetUIArray('N', nA, newLinesPerAxis, geometryParamSeen);
		gb.TryGetUIArray('L', nA, newMotorGear, geometryParamSeen);
		gb.TryGetUIArray('H', nA, newSpoolGear, geometryParamSeen);
		gb.TryGetUIArray('J', nA, newFullSteps, geometryParamSeen);
		gb.TryGetFValue('W', newMoverWeight_kg, geometryParamSeen);
		gb.TryGetFloatArray('I', nA, newMinForce, geometryParamSeen);
		gb.TryGetFloatArray('X', nA, newMaxForce, geometryParamSeen);
		gb.TryGetFloatArray('Y', nA, newGuyWire, geometryParamSeen);
		gb.TryGetFloatArray('E', 3 * nA, newAttachments[0], geometryParamSeen);
		gb.TryGetFloatArray('C', nA, newTorque, geometryParamSeen);
		gb.TryGetFloatArray('T', nA, newHomeTension, geometryParamSeen);
		bool newFlexEnabled = flexEnabled;
		FlexAlgorithm newFlexAlgorithm = flexAlgorithm;
		int32_t flexCommand = 0;
		if (gb.TryGetIValue('F', flexCommand, seenFlexParam))
		{
			if (flexCommand == 0)
			{
				newFlexEnabled = false;
			}
			else if (flexCommand == 1)
			{
				newFlexEnabled = true;
				newFlexAlgorithm = FlexAlgorithm::Qp;
			}
			else if (flexCommand == 2)
			{
				newFlexEnabled = true;
				newFlexAlgorithm = FlexAlgorithm::Tikhonov;
			}
			else
			{
				reply.printf("Unknown flex algorithm: %d", (int)flexCommand);
				error = true;
				return false;
			}
		}
		gb.TryGetBValue('B', newIgnoreGravity, geometryParamSeen);
		gb.TryGetBValue('P', newIgnorePretension, geometryParamSeen);
		bool resetDrumState = false;
		bool seenDrumReset = false;
		gb.TryGetBValue('D', resetDrumState, seenDrumReset);

		// Everything parsed and validated: make the new values live.
		anchorMode = (HangprinterAnchorMode)unsignedAnchorMode;
		memcpyf(spoolRadii, newSpoolRadii, nA);
		memcpy(mechanicalAdvantage, newMA, nA * sizeof(uint32_t));
		memcpy(linesPerSpool, newLinesPerSpool, nA * sizeof(uint32_t));
		memcpy(linesPerAxis, newLinesPerAxis, nA * sizeof(uint32_t));
		memcpy(motorGearTeeth, newMotorGear, nA * sizeof(uint32_t));
		memcpy(spoolGearTeeth, newSpoolGear, nA * sizeof(uint32_t));
		memcpy(fullStepsPerMotorRev, newFullSteps, nA * sizeof(uint32_t));
		moverWeight_kg = newMoverWeight_kg;
		memcpyf(minForce_Newton, newMinForce, nA);
		memcpyf(maxForce_Newton, newMaxForce, nA);
		memcpyf(guyWireLengths, newGuyWire, nA);
		memcpyf(attachments[0], newAttachments[0], 3 * nA);
		memcpyf(torqueConstants, newTorque, nA);
		memcpyf(homeTension, newHomeTension, nA);
		flexEnabled = newFlexEnabled;
		flexAlgorithm = newFlexAlgorithm;
		ignoreGravity = newIgnoreGravity;
		ignorePretension = newIgnorePretension;
		if (springSeen)
		{
			springKPerUnitLength = newSpringKPerUnitLength;
			geometryParamSeen = true;
		}
		if (spoolModelSeen)
		{
			spoolBuildupFactor = newSpoolBuildupFactor;
			spoolFlattening = newSpoolFlattening;
			strainedSpoolStorage = newStrainedSpoolStorage != 0.0F;
			geometryParamSeen = true;
		}
		const bool nonStorageOnlyGeometryParamSeen = geometryParamSeen;
		if (initialStorageSeen)
		{
			memcpyf(initialStorageTension, newInitialStorageTension, nA);
			geometryParamSeen = true;
		}

		const bool radiiChanged = !ArraysEqual(oldSpoolRadii, spoolRadii, nA);
		const bool maChanged = !ArraysEqual(oldMA, mechanicalAdvantage, nA);
		const bool linesPerAxisChanged = !ArraysEqual(oldLinesPerAxis, linesPerAxis, nA);
		const bool springChanged = (springKPerUnitLength != oldSpringKPerUnitLength);
		const bool homeTensionChanged = !ArraysEqual(oldHomeTension, homeTension, nA);
		const bool initialStorageTensionChanged = !ArraysEqual(oldInitialStorageTension, initialStorageTension, nA);
		const bool storageLawChanged = (spoolFlattening != oldSpoolFlattening)
			|| (strainedSpoolStorage != oldStrainedSpoolStorage)
			|| (spoolBuildupFactor != oldSpoolBuildupFactor)
			|| radiiChanged || maChanged || linesPerAxisChanged
			|| initialStorageTensionChanged
			|| (springChanged && (oldStrainedSpoolStorage || strainedSpoolStorage));
		const bool stepScaleChanged = radiiChanged || maChanged
			|| !ArraysEqual(oldMotorGear, motorGearTeeth, nA)
			|| !ArraysEqual(oldSpoolGear, spoolGearTeeth, nA)
			|| !ArraysEqual(oldFullSteps, fullStepsPerMotorRev, nA);
		const bool otherParamChanged = (anchorMode != oldAnchorMode)
			|| !ArraysEqual(oldLinesPerSpool, linesPerSpool, nA)
			|| (moverWeight_kg != oldMoverWeight_kg)
			|| !ArraysEqual(oldMinForce, minForce_Newton, nA)
			|| !ArraysEqual(oldMaxForce, maxForce_Newton, nA)
			|| !ArraysEqual(oldGuyWire, guyWireLengths, nA)
			|| !ArraysEqual(&oldAttachments[0][0], &attachments[0][0], 3 * nA)
			|| !ArraysEqual(oldTorque, torqueConstants, nA)
			|| homeTensionChanged
			|| (ignoreGravity != oldIgnoreGravity)
			|| (ignorePretension != oldIgnorePretension)
			|| springChanged;
		const bool anyParamChanged = storageLawChanged || stepScaleChanged || otherParamChanged;

		if (seenDrumReset && resetDrumState)
		{
			if (anyParamChanged || seenFlexParam)
			{
				Recalc();
			}
			InitializePhysicalStorageState(oldPositionKnown ? oldPosition : nullptr, MovementState::GetLastKnownEndpoints());
		}
		else if (anyParamChanged)
		{
			Recalc();
			ApplyParameterChangeToPhysicsStates(nA, oldTracked, storageLawChanged, stepScaleChanged);
		}
		else if (seenFlexParam)
		{
			Recalc();
			SyncPhysicsActiveFlags();
		}
		else if (!geometryParamSeen && !seenDrumReset)
		{
			reply.printf("M666 A%u Q%.4f K%.4f V%u\n", (unsigned)anchorMode, (double)spoolBuildupFactor,
				(double)spoolFlattening, strainedSpoolStorage ? 1u : 0u);

			reply.lcatf("R%.2f", (double)spoolRadii[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.2f", (double)spoolRadii[i]);
			}

			reply.lcatf("U%d", (int)mechanicalAdvantage[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%d", (int)mechanicalAdvantage[i]);
			}

			reply.lcatf("O%d", (int)linesPerSpool[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%d", (int)linesPerSpool[i]);
			}

			reply.lcatf("N%d", (int)linesPerAxis[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%d", (int)linesPerAxis[i]);
			}

			reply.lcatf("L%d", (int)motorGearTeeth[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%d", (int)motorGearTeeth[i]);
			}

			reply.lcatf("H%d", (int)spoolGearTeeth[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%d", (int)spoolGearTeeth[i]);
			}

			reply.lcatf("J%d", (int)fullStepsPerMotorRev[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%d", (int)fullStepsPerMotorRev[i]);
			}
			reply.lcatf("W%.5f\n", (double)moverWeight_kg);
			reply.lcatf("S%.2f\n", (double)springKPerUnitLength);

			reply.lcatf("I%.1f", (double)minForce_Newton[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.1f", (double)minForce_Newton[i]);
			}

			reply.lcatf("X%.1f", (double)maxForce_Newton[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.1f", (double)maxForce_Newton[i]);
			}

			reply.lcatf("Y%.1f", (double)guyWireLengths[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.1f", (double)guyWireLengths[i]);
			}

			reply.lcatf("C%.4f", (double)torqueConstants[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.4f", (double)torqueConstants[i]);
			}

			reply.lcatf("E%.3f:%.3f:%.3f", (double)attachments[0][X_AXIS], (double)attachments[0][Y_AXIS], (double)attachments[0][Z_AXIS]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.3f:%.3f:%.3f", (double)attachments[i][X_AXIS], (double)attachments[i][Y_AXIS], (double)attachments[i][Z_AXIS]);
			}

			reply.lcatf("T%.2f", (double)homeTension[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.2f", (double)homeTension[i]);
			}

			reply.lcatf("Z%.2f", (double)initialStorageTension[0]);
			for (size_t i = 1; i < numAnchors; ++i)
			{
				reply.catf(":%.2f", (double)initialStorageTension[i]);
			}
			const uint32_t flexValue = flexEnabled ? ((flexAlgorithm == FlexAlgorithm::Tikhonov) ? 2u : 1u) : 0u;
			reply.lcatf("F%u B%u P%u", static_cast<unsigned int>(flexValue), ignoreGravity ? 1u : 0u, ignorePretension ? 1u : 0u);
		}
		if (stretchHeld && (anyParamChanged || seenFlexParam))
		{
			memcpyf(heldStretch, oldStretch, HANGPRINTER_MAX_ANCHORS);
			heldStretchKnown = true;
		}
		requiresRehome = nonStorageOnlyGeometryParamSeen;
		if (requiresRehome && tightenedByHoming && !plannedStretchApplied)
		{
			memcpyf(heldStretch, oldStretch, HANGPRINTER_MAX_ANCHORS);
			heldStretchKnown = plannedStretchApplied = executedStretchApplied = true;
		}
		if (geometryParamSeen || (seenDrumReset && resetDrumState))
		{
			flexChangePending = false;
		}
		else if (seenFlexParam && (oldFlexEnabled != flexEnabled || oldFlexAlgorithm != flexAlgorithm))
		{
			// Keep the pose across the flex change only if it was known, else the next forward transform must find it afresh
			if (oldPositionKnown)
			{
				memcpyf(posBeforeFlexChange, oldPosition, 3);
				memcpyi32(motorPosBeforeFlexChange, MovementState::GetLastKnownEndpoints(), numAnchors);
			}
			flexChangePending = oldPositionKnown;
		}
	}
	else
	{
		return Kinematics::Configure(mCode, gb, reply, error);
	}
	return requiresRehome;
}

// Convert Cartesian coordinates to motor coordinates, returning true if successful
// Bits in a move's transition that say whether it leaves the modeled line stretch in or out. A raw motor move sets neither.
static constexpr uint32_t StretchAppliedFlag = 1u << 16;
static constexpr uint32_t StretchRemovedFlag = 1u << 17;

static void UpdateStretchApplied(bool& applied, const hp_physics_move_transition& transition) noexcept
{
	if (transition.valid && (transition.active_flags & (StretchAppliedFlag | StretchRemovedFlag)) != 0u)
	{
		applied = (transition.active_flags & StretchAppliedFlag) != 0u;
	}
}

MovementError HangprinterKinematics::CartesianToMotorSteps(const float machinePos[], const float stepsPerMm[],
													size_t numVisibleAxes, size_t numTotalAxes, int32_t motorPos[], bool isCoordinated) const noexcept
{
	// Moves are planned by PlanMove. This declares where the motors are when the position is set, so it counts the stretch
	// only if the motors have already reeled it in, and then the stretch they did reel in.
	hp_physics_move_transition unused;
	return PoseToMotorSteps(machinePos, plannedStretchApplied, true, motorPos, unused);
}

MovementError HangprinterKinematics::PlanMove(const float machinePos[], const float stepsPerMm[],
											  size_t numVisibleAxes, size_t numTotalAxes, int32_t motorPos[],
											  bool isCoordinated, hp_physics_move_transition& transition) const noexcept
{
	const MovementError result = PoseToMotorSteps(machinePos, flexEnabled, false, motorPos, transition);
	transition.active_flags |= flexEnabled ? StretchAppliedFlag : StretchRemovedFlag;
	return result;
}

MovementError HangprinterKinematics::PoseToMotorSteps(const float machinePos[], bool applyStretch, bool declaring, int32_t motorPos[],
													  hp_physics_move_transition& transition) const noexcept
{
	hp_physics_transition_clear(&transition);
	float corrections[HANGPRINTER_MAX_ANCHORS] = {};
	float routedLengths[HANGPRINTER_MAX_ANCHORS];
	double omrNow[HANGPRINTER_MAX_ANCHORS] = {};
	RoutedLengths(machinePos, routedLengths);
	const bool histTracked = IsSpoolHistoryTracked();
	if (applyStretch)
	{
		PayoutCorrections(machinePos, routedLengths, corrections, nullptr, &plannedState, omrNow);
		if (declaring && heldStretchKnown)
		{
			for (size_t i = 0; i < numAnchors; ++i)
			{
				corrections[i] = homeFlex[i] - heldStretch[i];
			}
		}
	}
	else if (histTracked)
	{
		float directionForces[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
		StaticForces(machinePos, directionForces);
		for (size_t i = 0; i < numAnchors; ++i)
		{
			const float tension = directionForces[i] / (float)(mechanicalAdvantage[i] * linesPerAxis[i]);
			omrNow[i] = hp_spool_one_minus_rho_strand((double)tension, (double)spoolRadii[i],
													  (double)spoolFlattening, strainedSpoolStorage ? 1 : 0,
													  (double)springKPerUnitLength);
		}
	}
	MovementError result = MovementError::ok;
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const float payout = hp_relative_payout(routedLengths[i], distancesOrigin[i], corrections[i]);
		RoundToInt32(result, RelativePayoutToMotorSteps(payout, i), motorPos[i]);
		transition.winding_omr[i] = (histTracked && std::isfinite(omrNow[i]))
			? (float)hp_spool_clamp_omr(omrNow[i]) : 0.0F;
	}
	if (result != MovementError::ok)
	{
		hp_physics_transition_clear(&transition);
		return result;
	}
	RecordKnownCartesianPos(machinePos);
	transition.active_flags = histTracked ? (uint32_t)HP_PHYSICS_FLAG_SPOOL_HISTORY : 0u;
	transition.generation = plannedState.generation;
	transition.num_axes = (uint16_t)numAnchors;
	transition.valid = 1u;
	return result;
}

void HangprinterKinematics::PlanRawMotorMove(const int32_t motorPos[], const float stepsPerMm[],
											 size_t numVisibleAxes, size_t numTotalAxes,
											 hp_physics_move_transition& transition) const noexcept
{
	hp_physics_transition_clear(&transition);
	const bool histTracked = IsSpoolHistoryTracked();
	transition.active_flags = histTracked ? (uint32_t)HP_PHYSICS_FLAG_SPOOL_HISTORY : 0u;
	transition.generation = plannedState.generation;
	transition.num_axes = (uint16_t)numAnchors;
	transition.valid = 1u;
	if (!histTracked)
	{
		return;
	}
	float endPos[MaxAxes] = { 0.0F };
	float forces[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	bool haveForces = false;
	if (ReconstructAtPhysicsState(motorPos, plannedState, endPos)
		&& IsReachable(endPos, AxesBitmap::MakeLowestNBits(3)))
	{
		StaticForces(endPos, forces);
		haveForces = true;
	}
	else
	{
		transition.active_flags |= (uint32_t)HP_PHYSICS_FLAG_UNCERTAIN;
	}
	for (size_t i = 0; i < numAnchors; ++i)
	{
		if (haveForces)
		{
			const double omr = hp_spool_axis_omr((double)forces[i], (double)mechanicalAdvantage[i],
												 (double)linesPerAxis[i], (double)spoolRadii[i],
												 (double)spoolFlattening, strainedSpoolStorage ? 1 : 0,
												 (double)springKPerUnitLength);
			if (std::isfinite(omr))
			{
				transition.winding_omr[i] = (float)omr;
			}
			else
			{
				transition.winding_omr[i] = (float)plannedState.spool[i].omr_init;
				transition.active_flags |= (uint32_t)HP_PHYSICS_FLAG_UNCERTAIN;
			}
		}
		else
		{
			transition.winding_omr[i] = (float)plannedState.spool[i].omr_init;
		}
	}
}

void HangprinterKinematics::CommitPlannedMove(const int32_t motorPos[], const hp_physics_move_transition& transition, size_t numTotalAxes) noexcept
{
	flexChangePending = false;
	if (transition.valid && (transition.active_flags & (StretchAppliedFlag | StretchRemovedFlag)) != 0u)
	{
		heldStretchKnown = false;
	}
	UpdateStretchApplied(plannedStretchApplied, transition);
	if (ApplyMotorCommit(plannedState, motorPos, transition))
	{
		plannedHasMotion = true;
	}
}

void HangprinterKinematics::CommitExecutedMove(const int32_t motorPos[], const hp_physics_move_transition& transition, size_t numTotalAxes) noexcept
{
	UpdateStretchApplied(executedStretchApplied, transition);
	if (ApplyMotorCommit(executedState, motorPos, transition))
	{
		executedHasMotion = true;
	}
}

void HangprinterKinematics::BeginReplayPlannedState() noexcept
{
	plannedState = executedState;
	plannedHasMotion = executedHasMotion;
	plannedStretchApplied = executedStretchApplied;
}

void HangprinterKinematics::ReplayPlannedMove(const int32_t motorPos[], const hp_physics_move_transition& transition, size_t numTotalAxes) noexcept
{
	UpdateStretchApplied(plannedStretchApplied, transition);
	if (ApplyMotorCommit(plannedState, motorPos, transition))
	{
		plannedHasMotion = true;
	}
}

void HangprinterKinematics::ComputeSpanElasticCorrections(const float machinePos[3],
														  const float routedLengths[HANGPRINTER_MAX_ANCHORS],
														  float directionForces[HANGPRINTER_MAX_ANCHORS],
														  float elasticCorrections[HANGPRINTER_MAX_ANCHORS]) const noexcept
{
	StaticForces(machinePos, directionForces);
	for (size_t i = 0; i < numAnchors; ++i)
	{
		// Convert per-line stretch (L1) plus series structural compliance (L3) to effector distance;
		// steps/mm already includes MA. Structural compliance never enters S4 spool storage (omrNow).
		const float springLength = routedLengths[i] * mechanicalAdvantage[i] + guyWireLengths[i];
		elasticCorrections[i] = homeFlex[i] - hp_total_span_extension(directionForces[i], SpringK(springLength),
			mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i]);
	}
}

void HangprinterKinematics::RebaseSinglePhysicsStateToPose(hp_physics_state& st, const float machinePos[], bool applyStretch) const noexcept
{
	if (!machinePos)
	{
		return;
	}
	float routedLengths[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	RoutedLengths(machinePos, routedLengths);
	const size_t limit = min<size_t>(numAnchors, (size_t)HP_PHYSICS_MAX_AXES);
	double targetValues[HANGPRINTER_MAX_ANCHORS] = {};
	const bool useRest = applyStretch && HasSpanCompliance() && !heldStretchKnown;
	if (applyStretch && heldStretchKnown)
	{
		for (size_t i = 0; i < limit; ++i)
		{
			targetValues[i] = (double)hp_relative_payout(routedLengths[i], distancesOrigin[i], homeFlex[i] - heldStretch[i]);
		}
		(void)hp_physics_state_rebase_enc(&st, targetValues);
	}
	else if (useRest)
	{
		float directionForces[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
		float elasticCorrections[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
		ComputeSpanElasticCorrections(machinePos, routedLengths, directionForces, elasticCorrections);
		for (size_t i = 0; i < limit; ++i)
		{
			targetValues[i] = (double)hp_relative_payout(routedLengths[i], distancesOrigin[i], elasticCorrections[i]);
		}
		(void)hp_physics_state_rebase_rest(&st, targetValues);
	}
	else
	{
		for (size_t i = 0; i < limit; ++i)
		{
			targetValues[i] = (double)hp_relative_payout(routedLengths[i], distancesOrigin[i], 0.0F);
		}
		(void)hp_physics_state_rebase_enc(&st, targetValues);
	}
}

void HangprinterKinematics::InitializePhysicalStorageState(const float machinePos[], const int32_t endpoints[]) noexcept
{
	flexChangePending = false;
	if (reprap.GetMove().IsSimulating())
	{
		plannedState = MakeHomePhysicsState(executedState.generation, false);
		plannedHasMotion = false;
		if (machinePos != nullptr)
		{
			float copyPos[MaxAxes] = { machinePos[0], machinePos[1], machinePos[2] };
			if (IsReachable(copyPos, AxesBitmap::MakeLowestNBits(3)))
			{
				RebaseSinglePhysicsStateToPose(plannedState, copyPos, plannedStretchApplied);
			}
		}
		return;
	}
	ResetPhysicsStatesToOrigin(false);
	if (endpoints != nullptr)
	{
		double curEnc[HANGPRINTER_MAX_ANCHORS] = {};
		const size_t limit = min<size_t>(numAnchors, (size_t)HP_PHYSICS_MAX_AXES);
		for (size_t i = 0; i < limit; ++i)
		{
			curEnc[i] = (double)MotorStepsToRelativePayout(endpoints[i], i);
		}
		(void)hp_physics_state_rebase_enc(&plannedState, curEnc);
		(void)hp_physics_state_rebase_enc(&executedState, curEnc);
	}
}

void HangprinterKinematics::OnCoordinatesRebased(AxesBitmap rebasedAxes, const float machinePos[],
												 size_t numVisibleAxes, size_t numTotalAxes) noexcept
{
	if (!machinePos || numVisibleAxes < 3)
	{
		return;
	}
	RebaseSinglePhysicsStateToPose(plannedState, machinePos, plannedStretchApplied);
	RecordKnownCartesianPos(machinePos);
	if (!reprap.GetMove().IsSimulating())
	{
		RebaseSinglePhysicsStateToPose(executedState, machinePos, executedStretchApplied);
	}
	flexChangePending = false;
}

void HangprinterKinematics::OnSimulationModeChanged(SimulationMode simMode) noexcept
{
	if (simMode == SimulationMode::off)
	{
		plannedState = executedState;
		plannedHasMotion = executedHasMotion;
		plannedStretchApplied = executedStretchApplied;
	}
}


// Line length from the anchor (a swivel pulley's entry point) to the mover,
// and where the line leaves the anchor towards it
float HangprinterKinematics::LineLength(const float pos[3], size_t i, float exit[3]) const noexcept
{
	if (!(pulleyRadii[i] > 0.0F))
	{
		memcpyf(exit, anchors[i], 3);
		return hyp3(pos, anchors[i]);
	}
	const double entry[3] = { anchors[i][0], anchors[i][1], anchors[i][2] };
	const double axis[3] = { swivelAxes[i][0], swivelAxes[i][1], swivelAxes[i][2] };
	const double p[3] = { pos[0], pos[1], pos[2] };
	double out[3];
	const double length = hp_swivel_length(entry, axis, pulleyRadii[i], p, out);
	for (size_t j = 0; j < 3; ++j)
	{
		exit[j] = (float)out[j];
	}
	return (float)length;
}

// How much of the free span's sideways curvature the turning fork takes away,
// across the wheel plane with the given normal (see hp_swivel_turn)
float HangprinterKinematics::LineTurn(const float pos[3], size_t i, const float exit[3], float normal[3]) const noexcept
{
	normal[0] = normal[1] = normal[2] = 0.0F;
	if (!(pulleyRadii[i] > 0.0F))
	{
		return 0.0F;
	}
	const double entry[3] = { anchors[i][0], anchors[i][1], anchors[i][2] };
	const double axis[3] = { swivelAxes[i][0], swivelAxes[i][1], swivelAxes[i][2] };
	const double p[3] = { pos[0], pos[1], pos[2] };
	const double e[3] = { exit[0], exit[1], exit[2] };
	double n[3];
	const double k = hp_swivel_turn(entry, axis, pulleyRadii[i], p, e, n);
	for (size_t j = 0; j < 3; ++j)
	{
		normal[j] = (float)n[j];
	}
	return (float)k;
}

void HangprinterKinematics::LineExits(const float pos[3], float exits[HANGPRINTER_MAX_ANCHORS][3]) const noexcept
{
	for (size_t i = 0; i < numAnchors; ++i)
	{
		LineLength(pos, i, exits[i]);
	}
}

inline float HangprinterKinematics::MotorStepsToRelativePayout(const int32_t motorPos, size_t axis) const noexcept
{
	if (useConstantSpoolModel[axis])
	{
		return (float)motorPos / stepsPerMmAtOrigin[axis];
	}
	const float deltaRadius = motorPos / k0[axis];
	return deltaRadius * (2.0F * spoolRadii[axis] + deltaRadius) / k2[axis];
}


float HangprinterKinematics::RelativePayoutToMotorSteps(float payout, size_t i) const noexcept
{
	if (useConstantSpoolModel[i])
	{
		return payout * stepsPerMmAtOrigin[i];
	}
	const float radius = fastSqrtf(spoolRadiiSq[i] + payout * k2[i]);
	return payout * (k0[i] * k2[i]) / (radius + spoolRadii[i]);
}

void HangprinterKinematics::RoutedLengths(const float pos[3], float lengths[]) const noexcept
{
	for (size_t i = 0; i < numAnchors; ++i)
	{
		float exit[3];
		lengths[i] = LineLength(pos, i, exit);
	}
}

void HangprinterKinematics::PayoutCorrections(float const machinePos[3],
                                          float corrections[HANGPRINTER_MAX_ANCHORS], const hp_sheave_route *routes,
                                          const hp_physics_state *state, double *outOmr) const noexcept {
	float routedLengths[HANGPRINTER_MAX_ANCHORS];
	RoutedLengths(machinePos, routedLengths);
	PayoutCorrections(machinePos, routedLengths, corrections, routes, state, outOmr);
}


bool HangprinterKinematics::ValidSheaveState(const hp_sheave_route routes[], size_t count) const noexcept {
    if (!flexEnabled || !routes || count != numAnchors || !(springKPerUnitLength > 0)) return false;
    for (size_t i = 0; i < count; ++i)
        if (!linesPerAxis[i] || !mechanicalAdvantage[i] ||
            !hp_valid_sheave_route(routes[i], mechanicalAdvantage[i])) return false;
    return true;
}

bool HangprinterKinematics::EvaluateAtPhysicsState(const float pos[3], const hp_physics_state& state,
                                                   float corrections[], const hp_sheave_route *routes,
                                                   size_t routeCount) const noexcept {
    if (!pos || !corrections || !ValidPhysicsState(state)) return false;
    if ((routes || routeCount) && !ValidSheaveState(routes, routeCount)) return false;
    for (size_t j = 0; j < 3; ++j)
        if (!std::isfinite(pos[j])) return false;
    if (!flexEnabled) {
        std::fill_n(corrections, numAnchors, 0.0F);
        return true;
    }
    float lengths[HANGPRINTER_MAX_ANCHORS];
    RoutedLengths(pos, lengths);
    for (size_t i = 0; i < numAnchors; ++i)
        if (!std::isfinite(lengths[i])) return false;
    PayoutCorrections(pos, lengths, corrections, routes, &state);
    for (size_t i = 0; i < numAnchors; ++i)
        if (!std::isfinite(corrections[i])) return false;
    return true;
}

bool HangprinterKinematics::EvaluateSheavePayout(const float pos[3], const hp_sheave_route routes[],
                                                size_t count, float corrections[]) const noexcept {
    if (!ValidSheaveState(routes, count)) return false;
    return EvaluateAtPhysicsState(pos, plannedState, corrections, routes, count);
}

void HangprinterKinematics::PayoutCorrections(float const machinePos[3], float const routedLengths[HANGPRINTER_MAX_ANCHORS],
                                          float corrections[HANGPRINTER_MAX_ANCHORS], const hp_sheave_route *routes,
                                          const hp_physics_state *state, double *outOmr) const noexcept {
	float directionForces[HANGPRINTER_MAX_ANCHORS] = { 0.0F }; // desired force in each direction
	ComputeSpanElasticCorrections(machinePos, routedLengths, directionForces, corrections);
	const hp_physics_state *st = state ? state : &plannedState;
	const bool historyTracked = IsSpoolHistoryTracked();
	const bool historyCompensated = HasSpoolPhysicsConfigured();

	for (size_t i = 0; i < numAnchors; ++i) {
		float tension = directionForces[i] / (float)(mechanicalAdvantage[i] * linesPerAxis[i]);
        if (routes && routes[i].count) {
            const auto &r = routes[i];
            const float proximal = hp_proximal_tension(directionForces[i] / linesPerAxis[i],
                r.carrying_before, r.contacts, r.count);
            corrections[i] -= (proximal - tension) * guyWireLengths[i] / (springKPerUnitLength * mechanicalAdvantage[i]);
            tension = proximal;
        }
		const double omrNow = historyTracked
			? hp_spool_one_minus_rho_strand((double)tension, (double)spoolRadii[i], (double)spoolFlattening,
											strainedSpoolStorage ? 1 : 0, (double)springKPerUnitLength)
			: 0.0;
		if (outOmr != nullptr) {
			outOmr[i] = omrNow;
		}
		if (historyCompensated) {
			const double restPayout = (double)hp_relative_payout(routedLengths[i], distancesOrigin[i], corrections[i]);
			const double encTarget = hp_spool_preview_enc(&st->spool[i], restPayout, omrNow);
			corrections[i] += (float)(encTarget - restPayout);
		}
	}
}

// Start of forward kinematics stuff
float HangprinterKinematics::ResidualsAndDerivatives(
                                     const float linePositions[HANGPRINTER_MAX_ANCHORS],
                                     float const pos[3],
                                     float residuals[HANGPRINTER_MAX_ANCHORS],
                                     float jacobian[HANGPRINTER_MAX_ANCHORS][3],
                                     float (*hessians)[3][3], const hp_sheave_route *routes,
                                     const hp_physics_state *state) const noexcept {
	float baseImpact[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float impactPlus[3][HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	float impactMinus[3][HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	constexpr float impactStep = 1e-3F;

	// Motor positions include the stretch only after a move has applied it. Callers that supply a sheave state ask for
	// the enabled model instead.
	if (routes ? flexEnabled : plannedStretchApplied) {
		PayoutCorrections(pos, baseImpact, routes, state);
		for (size_t axis = 0; axis < 3; ++axis) {
			float shifted[3] = { pos[0], pos[1], pos[2] };
			shifted[axis] += impactStep;
			PayoutCorrections(shifted, impactPlus[axis], routes, state);
			shifted[axis] = pos[axis];
			shifted[axis] -= impactStep;
			PayoutCorrections(shifted, impactMinus[axis], routes, state);
		}
	}

	float cost = 0.0F;
	for (size_t i = 0; i < numAnchors; ++i) {
		// Lengths grow along the free span, from where the line leaves its anchor
		float exit[3];
		const float length = LineLength(pos, i, exit);
		float diff[3] = { pos[0] - exit[0], pos[1] - exit[1], pos[2] - exit[2] };
		float distance = norm(diff);
		if (distance < 1e-6F) {
			distance = 1e-6F;
		}
		const float invLen = 1.0F / distance;
		const float invLen3 = invLen * invLen * invLen;

		const float flex = baseImpact[i];
		const float foundLinePos = hp_relative_payout(length, distancesOrigin[i], flex);
		residuals[i] = foundLinePos - linePositions[i];

		if (hessians) {
			float (&H)[3][3] = hessians[i];
			float normal[3];
			const float turn = LineTurn(pos, i, exit, normal) * invLen;
			for (size_t r = 0; r < 3; ++r) {
				for (size_t c = 0; c < 3; ++c) {
					const float id = (r == c) ? invLen : 0.0F;
					H[r][c] = id - diff[r] * diff[c] * invLen3 - turn * normal[r] * normal[c];
				}
			}
		}

		for (size_t axis = 0; axis < 3; ++axis) {
			const float impactDeriv = (impactPlus[axis][i] - impactMinus[axis][i]) / (2.0F * impactStep);
			jacobian[i][axis] = diff[axis] * invLen + impactDeriv;
		}

		cost += 0.5F * residuals[i] * residuals[i];
	}
	return cost;
}

static bool solveNormalSystem(const float JTJ[3][3], const float rhs[3], float delta[3]) {
	FixedMatrix<float, 3, 4> system{};
	for (size_t r = 0; r < 3; ++r) {
		for (size_t c = 0; c < 3; ++c) {
			system(r, c) = JTJ[r][c];
		}
		system(r, 3) = rhs[r];
	}
	if (!system.GaussJordan(3, 4)) {
		return false;
	}
	delta[0] = system(0, 3);
	delta[1] = system(1, 3);
	delta[2] = system(2, 3);
	return true;
}

void HangprinterKinematics::AccumulateJtJandGrad(
       float const J[HANGPRINTER_MAX_ANCHORS][3],
       float const residuals[HANGPRINTER_MAX_ANCHORS],
       float JTJ[3][3], float grad[3]) const noexcept {
	for (size_t i = 0; i < 3; ++i) {
		grad[i] = 0.0F;
		for (size_t j = 0; j < 3; ++j) {
			JTJ[i][j] = 0.0F;
		}
	}

	for (size_t i = 0; i < numAnchors; ++i) {
		grad[0] += J[i][0] * residuals[i];
		grad[1] += J[i][1] * residuals[i];
		grad[2] += J[i][2] * residuals[i];

		JTJ[0][0] += J[i][0] * J[i][0];
		JTJ[0][1] += J[i][0] * J[i][1];
		JTJ[0][2] += J[i][0] * J[i][2];
		JTJ[1][0] += J[i][1] * J[i][0];
		JTJ[1][1] += J[i][1] * J[i][1];
		JTJ[1][2] += J[i][1] * J[i][2];
		JTJ[2][0] += J[i][2] * J[i][0];
		JTJ[2][1] += J[i][2] * J[i][1];
		JTJ[2][2] += J[i][2] * J[i][2];
	}
}


// A 3T (no rotations) version of Henry Mahnke & Ryan J. Caverly's
// "Fast and Reliable Iterative Cable-Driven Parallel Robot Forward Kinematics: A Quadratic Approximation Approach"
// https://doi.org/10.1007/978-3-031-94608-0_1
// Extensive testing and comparisons to other methods done in
// github.com/tobbelobb/hangprinter-forward-transform
HangprinterKinematics::SolverResult HangprinterKinematics::SolveHybrid(
                                      const float linePositions[HANGPRINTER_MAX_ANCHORS],
                                      float initial[3],
                                      float eta,
                                      float tol,
                                      size_t halleyIters,
                                      size_t maxIters, const hp_sheave_route *routes,
                                      const hp_physics_state *state) const noexcept {
	SolverResult result{};
	result.pos[0] = initial[0];
	result.pos[1] = initial[1];
	result.pos[2] = initial[2];
    double geometry[HANGPRINTER_MAX_ANCHORS][3], ranges[HANGPRINTER_MAX_ANCHORS];
    for (size_t i=0;i<numAnchors;++i) {
        for (size_t j=0;j<3;++j) geometry[i][j]=anchors[i][j];
        // Seed swivel pulleys as pinholes at their entry points
        ranges[i]=double(norm(anchors[i]))+linePositions[i];
    }
    double candidates[3][3], normal[3]; int planar=0;
    int candidateCount=hp_range_candidates(geometry,ranges,numAnchors,candidates,normal,&planar);
    if (!candidateCount) return result;
    float residuals0[HANGPRINTER_MAX_ANCHORS], J0[HANGPRINTER_MAX_ANCHORS][3];
    double initialPos[3]={initial[0],initial[1],initial[2]};
    result.cost=hp_forward_allowed(geometry,numAnchors,(int)anchorMode,normal,planar,initialPos)
        ? ResidualsAndDerivatives(linePositions,initial,residuals0,J0,nullptr, routes, state)
        : std::numeric_limits<float>::infinity();
    for (int i=0;i<candidateCount;++i) {
        if (!hp_forward_allowed(geometry,numAnchors,(int)anchorMode,normal,planar,candidates[i])) continue;
        float trial[3]={(float)candidates[i][0],(float)candidates[i][1],(float)candidates[i][2]};
        float cost=ResidualsAndDerivatives(linePositions,trial,residuals0,J0,nullptr, routes, state);
        if (cost<result.cost) { result.cost=cost;for (int j=0;j<3;++j) result.pos[j]=trial[j]; }
    }
    if (!std::isfinite(result.cost)) return result;
	size_t iter = 0;
	for (; iter < halleyIters && iter < maxIters; ++iter) {
		float residuals[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
		float J[HANGPRINTER_MAX_ANCHORS][3];
		float H[HANGPRINTER_MAX_ANCHORS][3][3];
		result.cost = ResidualsAndDerivatives(linePositions, result.pos, residuals, J, H, routes, state);

		float Jbar[HANGPRINTER_MAX_ANCHORS][3];
		{
			float JTJ[3][3];
			float grad[3];
			AccumulateJtJandGrad(J, residuals, JTJ, grad);
			JTJ[0][0] += eta;
			JTJ[1][1] += eta;
			JTJ[2][2] += eta;

			float deltaLm[3] = { 0.0F };
			float rhs1[3] = {-grad[0], -grad[1], -grad[2]};
			if (!solveNormalSystem(JTJ, rhs1, deltaLm)) {
				break;
			}

			float Hbar[HANGPRINTER_MAX_ANCHORS][3];
			for (size_t i = 0; i < numAnchors; ++i) {
				Hbar[i][0] = deltaLm[0] * H[i][0][0] + deltaLm[1] * H[i][1][0] + deltaLm[2] * H[i][2][0];
				Hbar[i][1] = deltaLm[0] * H[i][0][1] + deltaLm[1] * H[i][1][1] + deltaLm[2] * H[i][2][1];
				Hbar[i][2] = deltaLm[0] * H[i][0][2] + deltaLm[1] * H[i][1][2] + deltaLm[2] * H[i][2][2];
			}

			for (size_t i = 0; i < numAnchors; ++i) {
				Jbar[i][0] = J[i][0] + 0.5F * Hbar[i][0];
				Jbar[i][1] = J[i][1] + 0.5F * Hbar[i][1];
				Jbar[i][2] = J[i][2] + 0.5F * Hbar[i][2];
			}
		}

		float delta[3] = { 0.0F };
		{
			float JTJ2[3][3];
			float grad2[3];
			AccumulateJtJandGrad(Jbar, residuals, JTJ2, grad2);
			JTJ2[0][0] += eta;
			JTJ2[1][1] += eta;
			JTJ2[2][2] += eta;

			float rhs2[3] = {-grad2[0], -grad2[1], -grad2[2]};
			if (!solveNormalSystem(JTJ2, rhs2, delta)) {
				break;
			}
		}

		result.pos[0] = result.pos[0] + delta[0];
		result.pos[1] = result.pos[1] + delta[1];
		result.pos[2] = result.pos[2] + delta[2];
        double position[3]={result.pos[0],result.pos[1],result.pos[2]};
        hp_reflect_above(geometry[0],normal,planar,position);
        for (int j=0;j<3;++j) result.pos[j]=position[j];
		result.iterations = iter + 1;
		if (norm(delta) < tol) {
			result.converged = true;
			break;
		}
	}

	for (; iter < maxIters && !result.converged; ++iter) {
		float residuals[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
		float J[HANGPRINTER_MAX_ANCHORS][3];
		result.cost = ResidualsAndDerivatives(linePositions, result.pos, residuals, J, nullptr, routes, state);

		float JTJ[3][3];
		float grad[3];
		AccumulateJtJandGrad(J, residuals, JTJ, grad);
		JTJ[0][0] += eta;
		JTJ[1][1] += eta;
		JTJ[2][2] += eta;

		float delta[3] = { 0.0F };
		float rhs3[3] = {-grad[0], -grad[1], -grad[2]};
		if (!solveNormalSystem(JTJ, rhs3, delta)) {
			break;
		}

		result.pos[0] = result.pos[0] + delta[0];
		result.pos[1] = result.pos[1] + delta[1];
		result.pos[2] = result.pos[2] + delta[2];
        double position[3]={result.pos[0],result.pos[1],result.pos[2]};
        hp_reflect_above(geometry[0],normal,planar,position);
        for (int j=0;j<3;++j) result.pos[j]=position[j];
		result.iterations = iter + 1;
		if (norm(delta) < tol) {
			result.converged = true;
			break;
		}
	}

	{
		float residuals[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
		float Jtmp[HANGPRINTER_MAX_ANCHORS][3];
		result.cost = ResidualsAndDerivatives(linePositions, result.pos, residuals, Jtmp, nullptr, routes, state);
	}
    double finalPosition[3]={result.pos[0],result.pos[1],result.pos[2]};
    if (!hp_forward_allowed(geometry,numAnchors,(int)anchorMode,normal,planar,finalPosition)) result.converged=false;
	return result;
}


// Remember a valid Cartesian position as the placeholder for a failed forward transform.
// Simulated moves leave it alone, like the executed physics state, so a simulation cannot change it.
void HangprinterKinematics::RecordKnownCartesianPos(const float pos[]) const noexcept
{
	if (!reprap.GetMove().IsSimulating())
	{
		memcpyf(lastCartesianPos, pos, 3);
	}
}

// Convert motor coordinates to machine coordinates.
void HangprinterKinematics::MotorStepsToCartesian(const int32_t motorPos[], const float stepsPerMm[], size_t numVisibleAxes, size_t numTotalAxes, float machinePos[]) const noexcept
{
	(void)TryMotorStepsToCartesian(motorPos, stepsPerMm, numVisibleAxes, numTotalAxes, machinePos);
}

// Convert motor coordinates to machine coordinates, returning false if the forward transform failed (no convergence,
// cost above the acceptance threshold or a pose outside the allowed region). Then machinePos gets the last known
// Cartesian position, never the motor positions the caller may have left in it (e.g. after a G1 H2 move).
bool HangprinterKinematics::TryMotorStepsToCartesian(const int32_t motorPos[], const float stepsPerMm[], size_t numVisibleAxes, size_t numTotalAxes, float machinePos[]) const noexcept
{
	if (flexChangePending)
	{
		bool unchanged = true;
		for (size_t i = 0; i < numAnchors; ++i)
		{
			unchanged = unchanged && motorPos[i] == motorPosBeforeFlexChange[i];
		}
		if (unchanged)
		{
			memcpyf(machinePos, posBeforeFlexChange, 3);
			RecordKnownCartesianPos(posBeforeFlexChange);
			return true;
		}
		flexChangePending = false;
	}

	if (ReconstructAtSheaveState(motorPos, nullptr, 0, machinePos))
	{
		RecordKnownCartesianPos(machinePos);
		return true;
	}
	memcpyf(machinePos, lastCartesianPos, 3);
	return false;
}

bool HangprinterKinematics::ReconstructAtPhysicsState(const int32_t motorPos[], const hp_physics_state& state,
                                                      float machinePos[], const hp_sheave_route *routes,
                                                      size_t routeCount) const noexcept {
    if (!motorPos || !machinePos || !ValidPhysicsState(state)) return false;
    if ((routes || routeCount) && !ValidSheaveState(routes, routeCount)) return false;
	// Define the line positions the solver should try to find
	float linePositions[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
	for (size_t i = 0; i < numAnchors; ++i) {
		linePositions[i] = MotorStepsToRelativePayout(motorPos[i], i);
	};

	float guess[3] = { 0.0F };
	SolverResult const res = SolveHybrid(linePositions, guess, 1e-3F, 1e-3F, 3, 30, routes, &state);
	if (!res.converged || !std::isfinite(res.cost) || res.cost > 10.0F
	    || !std::isfinite(res.pos[0]) || !std::isfinite(res.pos[1]) || !std::isfinite(res.pos[2])) {
		return false;
	}
	machinePos[0] = res.pos[0];
	machinePos[1] = res.pos[1];
	machinePos[2] = res.pos[2];
	return true;
}

// A null state selects the ordinary frictionless position reconstruction.
bool HangprinterKinematics::ReconstructAtSheaveState(const int32_t motorPos[], const hp_sheave_route routes[],
                                                     size_t count, float machinePos[]) const noexcept {
    return ReconstructAtPhysicsState(motorPos, plannedState, machinePos, routes, count);
}

// End of forward kinematics stuff


bool HangprinterKinematics::IsReachable(float axesCoords[MaxAxes], AxesBitmap axes) const noexcept
{
    double geometry[HANGPRINTER_MAX_ANCHORS][3];
    for (size_t i=0;i<numAnchors;++i) for (size_t j=0;j<3;++j) geometry[i][j]=anchors[i][j];
    double position[3]={axesCoords[0],axesCoords[1],axesCoords[2]};
    return hp_reachable(geometry,numAnchors,(int)anchorMode,position);
}

// Limit the Cartesian position that the user wants to move to returning true if we adjusted the position
LimitPositionResult HangprinterKinematics::LimitPosition(float finalCoords[], const float * null initialCoords,
															size_t numVisibleAxes, AxesBitmap axesToLimit, bool isCoordinated, bool applyM208Limits) const noexcept
{
	bool limited = false;
	if (axesToLimit.Intersects(XyzAxes))
	{
		// If axes have been homed on a delta printer and this isn't a homing move, check for movements outside limits.
		// Skip this check if axes have not been homed, so that extruder-only moves are allowed before homing
		// Constrain the move to be within the build radius
		const float diagonalSquared = fsquare(finalCoords[X_AXIS]) + fsquare(finalCoords[Y_AXIS]);
		if (diagonalSquared > printRadiusSquared)
		{
			const float factor = fastSqrtf(printRadiusSquared / diagonalSquared);
			finalCoords[X_AXIS] *= factor;
			finalCoords[Y_AXIS] *= factor;
			limited = true;
		}

		if (applyM208Limits)
		{
			if (finalCoords[Z_AXIS] < reprap.GetMove().AxisMinimum(Z_AXIS))
			{
				finalCoords[Z_AXIS] = reprap.GetMove().AxisMinimum(Z_AXIS);
				limited = true;
			}
			else if (finalCoords[Z_AXIS] > reprap.GetMove().AxisMaximum(Z_AXIS))
			{
				finalCoords[Z_AXIS] = reprap.GetMove().AxisMaximum(Z_AXIS);
				limited = true;
			}
		}
        if (!IsReachable(finalCoords, axesToLimit)) {
            return LimitPositionResult::intermediateUnreachable;
        }
	}

	//TODO check intermediate positions, especially uif.when we support an offset radius
	return (limited) ? LimitPositionResult::adjusted : LimitPositionResult::ok;
}

// Return the initial Cartesian coordinates we assume after switching to this kinematics
void HangprinterKinematics::GetAssumedInitialPosition(size_t numAxes, float positions[]) const noexcept
{
	for (size_t i = 0; i < numAxes; ++i)
	{
		positions[i] = 0.0;
	}
}

// This function is called when a request is made to home the axes in 'toBeHomed' and the axes in 'alreadyHomed' have already been homed.
// If we can proceed with homing some axes, return the name of the homing file to be called.
// If we can't proceed because other axes need to be homed first, return nullptr and pass those axes back in 'mustBeHomedFirst'.
AxesBitmap HangprinterKinematics::GetHomingFileName(AxesBitmap toBeHomed, AxesBitmap alreadyHomed, size_t numVisibleAxes, const StringRef& filename) const noexcept
{
	filename.copy("homeall.g");
	return AxesBitmap();
}

float HangprinterKinematics::GetEndstopPosition(size_t drive, bool highEnd) noexcept
{
	// Hangprinter homing is not supported
	return Kinematics::GetEndstopPosition(drive, highEnd);
}

// Return the drivers that control an axis or anchor line
LogicalDrivesBitmap HangprinterKinematics::GetControllingDrives(size_t axis, bool forHoming) const noexcept
{
	return (forHoming || axis >= numAnchors)
			? LogicalDrivesBitmap::MakeFromBits(axis)
				: LogicalDrivesBitmap::MakeLowestNBits(numAnchors);
}

// Return the axes that we can assume are homed after executing a G92 command to set the specified axis coordinates
AxesBitmap HangprinterKinematics::AxesAssumedHomed(AxesBitmap g92Axes) const noexcept
{
	// If all of X, Y and Z have been specified then we know the positions of all 4 spool motors, otherwise we don't
	if ((g92Axes & XyzAxes) == XyzAxes)
	{
		for (size_t i = 3; i < numAnchors; ++i)
		{
			g92Axes.SetBit(i);
		}
	}
	else
	{
		g92Axes &= ~XyzAxes;
	}
	return g92Axes;
}

// Return the set of axes that must be homed prior to regular movement of the specified axes
AxesBitmap HangprinterKinematics::MustBeHomedAxes(AxesBitmap axesMoving, bool disallowMovesBeforeHoming) const noexcept
{
	if (axesMoving.Intersects(XyzAxes))
	{
		axesMoving |= XyzAxes;
	}
	return axesMoving;
}

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE

// Write the parameters to a file, returning true if success.
// Each line stays within the G-code line limit so that M501 can read it back.
bool HangprinterKinematics::WriteCalibrationParameters(FileStore *f) const noexcept
{
	// One parameter per line keeps each command below the G-code line limit
	String<255> line;
	auto write = [f, &line]() noexcept { line.cat("\n"); return f->Write(line.c_str()); };
	auto writeFloats = [&](const char *command, char letter, const float *values, size_t count, const char *format) noexcept {
		line.printf("%s %c", command, letter);
		for (size_t i = 0; i < count; ++i)
		{
			if (i != 0)
			{
				line.cat(":");
			}
			line.catf(format, (double)values[i]);
		}
		return write();
	};
	auto writeUnsigned = [&](char letter, const uint32_t *values) noexcept {
		line.printf("M666 %c", letter);
		for (size_t i = 0; i < numAnchors; ++i)
		{
			line.catf(i == 0 ? "%u" : ":%u", (unsigned)values[i]);
		}
		return write();
	};

	line.printf("; Hangprinter parameters\nM669 K6 N%u", (unsigned)numAnchors);
	bool ok = write();
	for (size_t i = 0; ok && i < numAnchors; ++i)
	{
		ok = writeFloats("M669", ANCHOR_CHARS[i], anchors[i], 3, "%.3f");
	}
	if (!ok) return false;
	line.printf("M669 P%.1f", (double)printRadius);
	// Axes first: a restored radius needs its axis already in place
	ok = write()
		&& writeFloats("M669", 'V', swivelAxes[0], 3 * numAnchors, "%.4f")
		&& writeFloats("M669", 'R', pulleyRadii, numAnchors, "%.3f");
	if (!ok) return false;

	line.printf("M666 A%u Q%.6f K%.6f V%u", (unsigned)anchorMode, (double)spoolBuildupFactor,
		(double)spoolFlattening, strainedSpoolStorage ? 1u : 0u);
	const uint32_t flexValue = flexEnabled ? ((flexAlgorithm == FlexAlgorithm::Tikhonov) ? 2u : 1u) : 0u;
	ok = write()
		&& writeFloats("M666", 'R', spoolRadii, numAnchors, "%.3f")
		&& writeUnsigned('U', mechanicalAdvantage)
		&& writeUnsigned('O', linesPerSpool)
		&& writeUnsigned('N', linesPerAxis)
		&& writeUnsigned('L', motorGearTeeth)
		&& writeUnsigned('H', spoolGearTeeth)
		&& writeUnsigned('J', fullStepsPerMotorRev);
	if (!ok) return false;
	line.printf("M666 W%.5f S%.2f", (double)moverWeight_kg, (double)springKPerUnitLength);
	ok = write()
		&& writeFloats("M666", 'I', minForce_Newton, numAnchors, "%.1f")
		&& writeFloats("M666", 'X', maxForce_Newton, numAnchors, "%.1f")
		&& writeFloats("M666", 'Y', guyWireLengths, numAnchors, "%.1f")
		&& writeFloats("M666", 'C', torqueConstants, numAnchors, "%.4f")
		&& writeFloats("M666", 'E', attachments[0], 3 * numAnchors, "%.3f")
		&& writeFloats("M666", 'T', homeTension, numAnchors, "%.2f")
		&& writeFloats("M666", 'Z', initialStorageTension, numAnchors, "%.2f")
		&& writeFloats("M666.1", 'C', structuralCompliance, numAnchors, "%.6f");
	if (!ok) return false;
	line.printf("M666.2 H%.1f", (double)strainTuningHeight);
	if (!write()) return false;
	line.printf("M666 F%u B%u P%u", static_cast<unsigned int>(flexValue), ignoreGravity ? 1u : 0u, ignorePretension ? 1u : 0u);
	return write();
}

// Write any calibration data that we need to resume a print after power fail, returning true if successful
bool HangprinterKinematics::WriteResumeSettings(FileStore *f) const noexcept
{
	return WriteCalibrationParameters(f);
}

#endif

// Print all the parameters for debugging
void HangprinterKinematics::PrintParameters(const StringRef& reply) const noexcept
{
	reply.printf("Anchor coordinates");
	for (size_t i = 0; i < numAnchors; ++i)
	{
		reply.catf(" (%.2f,%.2f,%.2f)", (double)anchors[i][X_AXIS], (double)anchors[i][Y_AXIS], (double)anchors[i][Z_AXIS]);
	}
	reply.cat("\n");
}

#if HANGPRINTER_DUAL_CAN
HangprinterKinematics::ODriveAnswer HangprinterKinematics::GetODrive3MotorCurrent(DriverId driver, const StringRef& reply) THROWS(GCodeException)
{
	const uint8_t cmd = CANSimple::MSG_GET_IQ;
	CanMessageBuffer * buf = CanInterface::ODrive::PrepareSimpleMessage(driver, reply);
	if (buf == nullptr)
	{
		return {};
	}
	buf->id = CanInterface::ODrive::ArbitrationId(driver, cmd);
	buf->remote = true; // Indicates that we expect an answer
	CanInterface::ODrive::FlushCanReceiveHardware();
	CanInterface::SendPlainMessageNoFree(buf);
	bool ok = CanInterface::ODrive::GetExpectedSimpleMessage(buf, driver, cmd, reply);
	float motorCurrent = 0.0;
	if (ok)
	{
		size_t const expectedResponseLength = 8;
		ok = (buf->dataLength == expectedResponseLength);
		if (ok)
		{
			motorCurrent = LoadLEF32(&(buf->msg.raw[4]));
		}
		else
		{
			reply.printf("Unexpected response length: %u", (unsigned int)buf->dataLength);
		}
	}
	CanMessageBuffer::Free(buf);
	if (ok)
	{
		return {true, motorCurrent};
	}
	return {};
}
#endif // HANGPRINTER_DUAL_CAN

#if HANGPRINTER_DUAL_CAN
// Encoder readings that M569.3 counts from
static CanAddress seenDrives[HANGPRINTER_MAX_ANCHORS] = { 0 };
static float referencePositions[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
static size_t numSeenDrives = 0;

void HangprinterKinematics::SetEncoderReferences(const DriverId drivers[], const float motorTurns[]) const noexcept
{
	for (size_t i = 0; i < numAnchors; ++i)
	{
		seenDrives[i] = drivers[i].boardAddress;
		referencePositions[i] = motorTurns[i];
	}
	numSeenDrives = numAnchors;
}

HangprinterKinematics::ODriveAnswer HangprinterKinematics::GetODrive3EncoderEstimate(DriverId const driver, bool const makeReference, const StringRef& reply, bool const subtractReference) THROWS(GCodeException)
{
	const uint8_t cmd = CANSimple::MSG_GET_ENCODER_ESTIMATES;
	size_t thisDriveIdx = 0;

	while (thisDriveIdx < numSeenDrives && seenDrives[thisDriveIdx] != driver.boardAddress)
	{
		thisDriveIdx++;
	}
	bool const newOne = (thisDriveIdx == numSeenDrives);
	if (newOne)
	{
		if (numSeenDrives < numAnchors)
		{
			seenDrives[thisDriveIdx] = driver.boardAddress;
			numSeenDrives++;
		}
		else // we don't have space for a new one
		{
			reply.printf("Max CAN addresses we can reference is %u. Can't reference board %d.", (unsigned int)numAnchors, driver.boardAddress);
			numSeenDrives = numAnchors;
			return {};
		}
	}

	CanMessageBuffer * buf = CanInterface::ODrive::PrepareSimpleMessage(driver, reply);
	if (buf == nullptr)
	{
		if (newOne)
		{
			seenDrives[thisDriveIdx] = 0;
			numSeenDrives--;
		}
		return {};
	}

	buf->id = CanInterface::ODrive::ArbitrationId(driver, cmd);
	buf->remote = true; // Indicates that we expect an answer
	CanInterface::ODrive::FlushCanReceiveHardware();

	CanInterface::SendPlainMessageNoFree(buf);

	bool ok = CanInterface::ODrive::GetExpectedSimpleMessage(buf, driver, cmd, reply);
	float encoderEstimate = 0.0;
	if (ok)
	{
		size_t const expectedResponseLength = 8;
		ok = (buf->dataLength == expectedResponseLength);
		if (ok)
		{
			encoderEstimate = LoadLEF32(buf->msg.raw);
			if (makeReference)
			{
				referencePositions[thisDriveIdx] = encoderEstimate;
			}
			// Subtract reference value
			if (subtractReference)
			{
				encoderEstimate = encoderEstimate - referencePositions[thisDriveIdx];
			}
		}
		else
		{
			reply.printf("Unexpected response length: %u", (unsigned int)buf->dataLength);
		}
	}
	CanMessageBuffer::Free(buf);

	if (newOne && !ok)
	{
		seenDrives[thisDriveIdx] = 0;
		numSeenDrives--;
	}

	if (ok)
	{
		return {true, encoderEstimate};
	}

	return {};
}
#endif // HANGPRINTER_DUAL_CAN

#if HANGPRINTER_DUAL_CAN
// Strain storage tuning. With spool history compensation on, G28 needs to know how much strain the rope on the drums holds.
// The search winds every line in and out at a pull it commands, so it records that, in the history the motion planner uses
// later. The lines are about to be wound anew: start a history that homing fills in, uncertain until it hands it over.
void HangprinterKinematics::StartStrainTuning(const float holdForce[]) noexcept
{
	EndStrainTuning(false);
	strainTuning = IsSpoolHistoryCompensated();
	if (!strainTuning)
	{
		return;
	}
	ResetPhysicsStatesToOrigin(true);
	// Rope that homing did not wind itself was most likely wound by an earlier session, at about the pull that holds the
	// nozzle near the origin. Count it so while searching: that keeps the samples consistent with the rope homing winds.
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const double omr = hp_spool_axis_omr((double)holdForce[i], (double)mechanicalAdvantage[i], (double)linesPerAxis[i],
											 (double)spoolRadii[i], (double)spoolFlattening, strainedSpoolStorage ? 1 : 0,
											 (double)springKPerUnitLength);
		if (std::isfinite(omr))
		{
			executedState.spool[i].omr_init = omr;
			executedState.spool[i].rho_init = 1.0 - omr;
		}
	}
	executedHasMotion = true;
}

// The motors have moved to encMm (mm of line since the search started) pulling with force[] (N). Returns the rest length that
// the lines have let out since then: what the search must see to count rope at its real length.
void HangprinterKinematics::RecordStrainTuning(const float encMm[], const float force[], float restMm[]) noexcept
{
	for (size_t i = 0; i < numAnchors; ++i)
	{
		hp_spool_axis_state& spool = executedState.spool[i];
		const double omr = hp_spool_axis_omr((double)force[i], (double)mechanicalAdvantage[i], (double)linesPerAxis[i],
											 (double)spoolRadii[i], (double)spoolFlattening, strainedSpoolStorage ? 1 : 0,
											 (double)springKPerUnitLength);
		if (std::isfinite(omr) && std::isfinite(encMm[i]))
		{
			(void)hp_spool_commit_enc(&spool, (double)encMm[i], omr);
		}
		restMm[i] = (float)spool.rest_mm;
	}
}

// The nozzle has been found at machinePos, where the lines carry tension[]. Move the recorded history there: its rest length
// is what that much stretch leaves of the line lengths. Fills in where each motor stands in that history. From here on the
// history is known, unless G28 fails or rope of unknown history pays out.
void HangprinterKinematics::AlignStrainTuning(const float machinePos[3], const float tension[], float declaredPayout[]) noexcept
{
	float lengths[HANGPRINTER_MAX_ANCHORS];
	double rest[HANGPRINTER_MAX_ANCHORS] = {};
	double omr0[HANGPRINTER_MAX_ANCHORS] = {};
	RoutedLengths(machinePos, lengths);
	ComputeInitialStorageOmr(omr0);
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const float springK = SpringK(lengths[i] * mechanicalAdvantage[i] + guyWireLengths[i]);
		const float stretch = hp_total_span_extension(tension[i], springK, mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i]);
		rest[i] = (double)hp_relative_payout(lengths[i], distancesOrigin[i], homeFlex[i] - stretch);
		// Below the coils that homing wound, the rope is what it was
		executedState.spool[i].omr_init = omr0[i];
		executedState.spool[i].rho_init = 1.0 - omr0[i];
	}
	(void)hp_physics_state_rebase_rest(&executedState, rest);
	tunedFloorAxes = 0u;
	for (size_t i = 0; i < numAnchors; ++i)
	{
		declaredPayout[i] = (float)executedState.spool[i].enc_mm;
		tunedFloorAxes |= 1u << i;
	}
	hp_physics_state_set_uncertain(&executedState, 0);
	plannedState = executedState;
	plannedHasMotion = executedHasMotion = true;
	strainTuningPending = true;
}

// G28 has ended. If it failed after the history was handed over, the motors may have moved without the history knowing.
void HangprinterKinematics::EndStrainTuning(bool success) noexcept
{
	if (strainTuningPending && !success)
	{
		hp_physics_state_set_uncertain(&executedState, 1);
		hp_physics_state_set_uncertain(&plannedState, 1);
	}
	strainTuningPending = strainTuning = false;
}

float HangprinterKinematics::StrainTuningLift() const noexcept
{
	return (strainTuningPending) ? strainTuningHeight : 0.0F;
}
#endif // HANGPRINTER_DUAL_CAN

namespace
{
bool TryGetDriverDirectionForwards(DriverId driver, bool& forwards) noexcept
{
	const Move& move = reprap.GetMove();
	if (driver.IsLocal() && driver.localDriver >= move.GetNumActualDirectDrivers())
	{
		return false;
	}
	forwards = move.GetDirectionValue(driver);
	return true;
}
}

#if HANGPRINTER_DUAL_CAN
GCodeResult HangprinterKinematics::ReadODrive3AxisForce(DriverId const driver, const StringRef& reply, float setTorqueConstants[], uint32_t setMechanicalAdvantage[], uint32_t setSpoolGearTeeth[], uint32_t setMotorGearTeeth[], float setSpoolRadii[]) THROWS(GCodeException)
{
	static float torqueConstants_[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
	static uint32_t mechanicalAdvantage_[HANGPRINTER_MAX_ANCHORS] = { 0 };
	static uint32_t spoolGearTeeth_[HANGPRINTER_MAX_ANCHORS] = { 0 };
	static uint32_t motorGearTeeth_[HANGPRINTER_MAX_ANCHORS] = { 0 };
	static float spoolRadii_[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
	if (setTorqueConstants != nullptr && setMechanicalAdvantage != nullptr && setSpoolGearTeeth != nullptr &&
			setMotorGearTeeth != nullptr && setSpoolRadii != nullptr) {
		for(size_t i{0}; i < numAnchors; ++i) {
			torqueConstants_[i] = setTorqueConstants[i];
			mechanicalAdvantage_[i] = setMechanicalAdvantage[i];
			spoolGearTeeth_[i] = setSpoolGearTeeth[i];
			motorGearTeeth_[i] = setMotorGearTeeth[i];
			spoolRadii_[i] = setSpoolRadii[i];
		}
		return GCodeResult::ok;
	}

	HangprinterKinematics::ODriveAnswer const motorCurrent = GetODrive3MotorCurrent(driver, reply);
	if (motorCurrent.valid)
	{
		size_t const boardIndex = driver.boardAddress - 40;
		if (boardIndex >= numAnchors) {
			reply.catf("Board address not between 40 and %u: %d", (unsigned int)(39 + numAnchors), driver.boardAddress);
			return GCodeResult::error;
		}
		// This force calculation if very rough, assuming perfect data from ODrive,
		// perfect transmission between motor gear and spool gear,
		// the exact same line buildup on spool as we have at the origin,
		// and no losses from any of the bearings or eyelets in the motion system.
		float motorTorque_Nm = motorCurrent.value * torqueConstants_[boardIndex];
		bool directionForwards = true;
		if (TryGetDriverDirectionForwards(driver, directionForwards) && directionForwards)
		{
			motorTorque_Nm = -motorTorque_Nm;
		}
		float const lineTension = 1000.0 * (motorTorque_Nm * ((float)spoolGearTeeth_[boardIndex] / motorGearTeeth_[boardIndex])) / spoolRadii_[boardIndex];
		float const force = lineTension * mechanicalAdvantage_[boardIndex];
		reply.catf("%.2f, ", (double)(force));
		return GCodeResult::ok;
	}
	return GCodeResult::error;
}
#endif // HANGPRINTER_DUAL_CAN

#if HANGPRINTER_DUAL_CAN
GCodeResult HangprinterKinematics::ReadODrive3Encoder(DriverId const driver, GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	HangprinterKinematics::ODriveAnswer const estimate = GetODrive3EncoderEstimate(driver, gb.Seen('S'), reply, true);
	if (estimate.valid)
	{
		float directionCorrectedEncoderValue = estimate.value;
		bool directionForwards = true;
		if (TryGetDriverDirectionForwards(driver, directionForwards) && !directionForwards)
		{
			directionCorrectedEncoderValue *= -1.0F;
		}
		reply.catf("%.2f, ", (double)(directionCorrectedEncoderValue * 360.0));
		return GCodeResult::ok;
	}
	return GCodeResult::error;
}
#endif // HANGPRINTER_DUAL_CAN

namespace {
GCodeResult ComputeODrive3TorqueFromForceInternal(
	DriverId const driver, float const force_Newton, size_t const numAnchors,
	uint32_t const mechanicalAdvantage[], uint32_t const spoolGearTeeth[], uint32_t const motorGearTeeth[],
	float const spoolRadii[], float& motorTorque_Nm, bool& positionMode, const StringRef& reply) noexcept
{
	constexpr float MIN_TORQUE_N = 0.001F;
	positionMode = false;
	motorTorque_Nm = 0.0F;
	if (fabsf(force_Newton) < MIN_TORQUE_N)
	{
		positionMode = true;
		return GCodeResult::ok;
	}

	const int boardIndex = (int)driver.boardAddress - 40;
	if (boardIndex < 0 || boardIndex >= (int)numAnchors)
	{
		reply.catf("Board address not between 40 and %u: %d", (unsigned int)(39 + numAnchors), driver.boardAddress);
		return GCodeResult::error;
	}

	float const lineTension_N = force_Newton / mechanicalAdvantage[boardIndex];
	float const spoolTorque_Nm = lineTension_N * spoolRadii[boardIndex] * 0.001F;
	float motorTorque = spoolTorque_Nm * motorGearTeeth[boardIndex] / spoolGearTeeth[boardIndex];
	motorTorque = std::abs(motorTorque);
	bool directionForwards = true;
	if (TryGetDriverDirectionForwards(driver, directionForwards) && directionForwards)
	{
		motorTorque = -motorTorque;
	}
	motorTorque_Nm = motorTorque;
	return GCodeResult::ok;
}
} // namespace

GCodeResult HangprinterKinematics::ComputeODrive3TorqueFromForce(DriverId const driver, float force_Newton,
																																	float& motorTorque_Nm, bool& positionMode,
																																	const StringRef& reply) const noexcept
{
	return ComputeODrive3TorqueFromForceInternal(
		driver, force_Newton, numAnchors,
		mechanicalAdvantage, spoolGearTeeth, motorGearTeeth, spoolRadii,
		motorTorque_Nm, positionMode, reply);
}

#if HANGPRINTER_DUAL_CAN
GCodeResult HangprinterKinematics::SetODrive3TorqueModeInner(DriverId const driver, float const torque_Nm, const StringRef& reply) noexcept
{
	// Get a buffer
	CanMessageBuffer * buf = CanInterface::ODrive::PrepareSimpleMessage(driver, reply);
	if (buf == nullptr)
	{
		return GCodeResult::error;
	}

	// Set the right target torque
	buf->id = CanInterface::ODrive::ArbitrationId(driver, CANSimple::MSG_SET_INPUT_TORQUE);
	buf->dataLength = 4;
	buf->remote = false;
	memcpy(buf->msg.raw, &torque_Nm, sizeof(torque_Nm));
	CanInterface::SendPlainMessageNoFree(buf);

	// Enable Torque Control Mode
	buf->id = CanInterface::ODrive::ArbitrationId(driver, CANSimple::MSG_SET_CONTROLLER_MODES);
	buf->dataLength = 8;
	buf->remote = false;
	buf->msg.raw32[0] = CANSimple::CONTROL_MODE_TORQUE_CONTROL;
	buf->msg.raw32[1] = CANSimple::INPUT_MODE_PASSTHROUGH;
	CanInterface::SendPlainMessageNoFree(buf);

	CanMessageBuffer::Free(buf);
	return GCodeResult::ok;
}
#endif // HANGPRINTER_DUAL_CAN

#if HANGPRINTER_DUAL_CAN
GCodeResult HangprinterKinematics::SetODrive3PosMode(DriverId const driver, const StringRef& reply) noexcept
{
	HangprinterKinematics::ODriveAnswer const estimate = GetODrive3EncoderEstimate(driver, false, reply, false);
	if (estimate.valid)
	{
		float const desiredPos = estimate.value;
		CanMessageBuffer* buf = CanInterface::ODrive::PrepareSimpleMessage(driver, reply);
		if (buf == nullptr)
		{
			return GCodeResult::error;
		}
		buf->id = CanInterface::ODrive::ArbitrationId(driver, CANSimple::MSG_SET_INPUT_POS);
		buf->dataLength = 8;
		buf->remote = false;
		memset(buf->msg.raw32, 0, buf->dataLength); // four last bytes are velocity and torque setpoints. Zero them.
		memcpy(buf->msg.raw32, &desiredPos, sizeof(desiredPos));
		CanInterface::SendPlainMessageNoFree(buf);

		// Enable Position Control Mode
		buf->id = CanInterface::ODrive::ArbitrationId(driver, CANSimple::MSG_SET_CONTROLLER_MODES);
		buf->dataLength = 8;
		buf->remote = false;
		buf->msg.raw32[0] = CANSimple::CONTROL_MODE_POSITION_CONTROL;
		buf->msg.raw32[1] = CANSimple::INPUT_MODE_PASSTHROUGH;
		CanInterface::SendPlainMessageNoFree(buf);

		CanMessageBuffer::Free(buf);
		return GCodeResult::ok;
	}
	return GCodeResult::error;
}
#endif // HANGPRINTER_DUAL_CAN

#if HANGPRINTER_DUAL_CAN
GCodeResult HangprinterKinematics::SetODrive3TorqueMode(DriverId const driver, float force_Newton, const StringRef& reply,
																												uint32_t setMechanicalAdvantage[], uint32_t setSpoolGearTeeth[],
																												uint32_t setMotorGearTeeth[], float setSpoolRadii[]) noexcept
{
	static uint32_t mechanicalAdvantage_[HANGPRINTER_MAX_ANCHORS] = { 0 };
	static uint32_t spoolGearTeeth_[HANGPRINTER_MAX_ANCHORS] = { 0 };
	static uint32_t motorGearTeeth_[HANGPRINTER_MAX_ANCHORS] = { 0 };
	static float spoolRadii_[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
	if (setMechanicalAdvantage != nullptr && setSpoolGearTeeth != nullptr &&
			setMotorGearTeeth != nullptr && setSpoolRadii != nullptr) {
		for(size_t i{0}; i < numAnchors; ++i) {
			mechanicalAdvantage_[i] = setMechanicalAdvantage[i];
			spoolGearTeeth_[i] = setSpoolGearTeeth[i];
			motorGearTeeth_[i] = setMotorGearTeeth[i];
			spoolRadii_[i] = setSpoolRadii[i];
		}
		return GCodeResult::ok;
	}

	float motorTorque_Nm = 0.0F;
	bool positionMode = false;
	GCodeResult res = ComputeODrive3TorqueFromForceInternal(
		driver, force_Newton, numAnchors,
		mechanicalAdvantage_, spoolGearTeeth_, motorGearTeeth_, spoolRadii_,
		motorTorque_Nm, positionMode, reply);
	if (res != GCodeResult::ok)
	{
		return res;
	}

	if (positionMode)
	{
		res = SetODrive3PosMode(driver, reply);
		if (res == GCodeResult::ok)
		{
			reply.cat("pos_mode, ");
		}
		return res;
	}

	res = SetODrive3TorqueModeInner(driver, motorTorque_Nm, reply);
	if (res == GCodeResult::ok)
	{
		reply.catf("%.6f Nm, ", (double)motorTorque_Nm);
	}
	return res;
}
#endif // HANGPRINTER_DUAL_CAN


float HangprinterKinematics::SpringK(float const springLength) const noexcept {
	return springKPerUnitLength / springLength;
}


void HangprinterKinematics::StaticForces(float const machinePos[3], float F[HANGPRINTER_MAX_ANCHORS]) const noexcept {
	StaticForcesConfig cfg;
	cfg.ignoreGravity = ignoreGravity;
	cfg.ignorePretension = ignorePretension;
	cfg.massKg = moverWeight_kg;
	cfg.lambda = 0.001f;
	cfg.tol = 1e-3f;
	cfg.stepDamp = 0.75f;
	cfg.maxItersTarget = 100;
	cfg.Tmax = const_cast<float *>(maxForce_Newton);
	cfg.Tmin = const_cast<float *>(minForce_Newton);

	StaticForcesResult result;
	result.tensions = F;

	if (flexAlgorithm == FlexAlgorithm::Tikhonov) {
		StaticForcesTikhonov(machinePos, cfg, result);
	} else {
		StaticForcesQp(machinePos, cfg, result);
	}
}

static inline void unit_or_zero(const float v[3], float ret[3]) {
	const float n = norm(v);
	if (n > 0.0F) {
		const float inv = 1.0F / n;
		ret[0] = v[0]*inv;
		ret[1] = v[1]*inv;
		ret[2] = v[2]*inv;
	} else {
		ret[0] = 0.0F;
		ret[1] = 0.0F;
		ret[2] = 0.0F;
	}
}

static inline void build_direction_matrix(const float mover[3], const float anchors[HANGPRINTER_MAX_ANCHORS][3], int N, float *A) {
	for (int j = 0; j < N; ++j) {
		float diff[3] = { 0.0 };
		diff[0] = anchors[j][0] - mover[0];
		diff[1] = anchors[j][1] - mover[1];
		diff[2] = anchors[j][2] - mover[2];
		float unit[3] = { 0.0 };
		unit_or_zero(diff, unit);
		A[0 * N + j] = unit[0];
		A[1 * N + j] = unit[1];
		A[2 * N + j] = unit[2];
	}
}

// Columns hold the force and the moment about the centre of mass that a unit
// tension applies to the mover. Moments are divided by the RMS attachment
// distance so that all six rows are forces of comparable size.
static inline void build_wrench_matrix(const float mover[3], const float anchors[HANGPRINTER_MAX_ANCHORS][3],
                                       const float attachments[HANGPRINTER_MAX_ANCHORS][3], float invAttachmentRadius, int N, float *A) {
	build_direction_matrix(mover, anchors, N, A);
	for (int j = 0; j < N; ++j) {
		const float ux = A[0 * N + j], uy = A[1 * N + j], uz = A[2 * N + j];
		const float rx = attachments[j][0] * invAttachmentRadius;
		const float ry = attachments[j][1] * invAttachmentRadius;
		const float rz = attachments[j][2] * invAttachmentRadius;
		A[3 * N + j] = ry * uz - rz * uy;
		A[4 * N + j] = rz * ux - rx * uz;
		A[5 * N + j] = rx * uy - ry * ux;
	}
}

static inline bool chol_decompose(double *G, int k);
static inline void chol_solve(const double *L, int k, const double *b, double *x);

// Cholesky factor of A_f A_f^T + lambda I (M x M), where A_f holds the
// columns of A listed in cols
static inline void factor_gram(const float *A, int M, int N, const int *cols, int k, float lambda, double *S) {
	for (int r = 0; r < M; ++r) {
		for (int c = 0; c <= r; ++c) {
			double acc = r == c ? lambda : 0.0f;
			for (int p = 0; p < k; ++p) {
				acc += double(A[r * N + cols[p]]) * A[c * N + cols[p]];
			}
			S[r * M + c] = acc;
			S[c * M + r] = acc;
		}
	}
	chol_decompose(S, M);
}

static inline void solve_min_norm_T(const float *A, int M, int N, const float *Fext, float lambda, float *T) {
	int cols[HANGPRINTER_MAX_ANCHORS] = { 0 };
	for (int j = 0; j < N; ++j) {
		cols[j] = j;
	}
	double S[HANGPRINTER_MAX_ROWS * HANGPRINTER_MAX_ROWS];
	factor_gram(A, M, N, cols, N, lambda, S);
	double y[HANGPRINTER_MAX_ROWS];
	double rhs[HANGPRINTER_MAX_ROWS];
	for (int row = 0; row < M; ++row) rhs[row] = Fext[row];
	chol_solve(S, M, rhs, y);
	for (int j = 0; j < N; ++j) {
		double acc = 0.0f;
		for (int r = 0; r < M; ++r) {
			acc += A[r * N + j] * y[r];
		}
		T[j] = acc;
	}
}

static inline void build_null_projector(const float *A, int M, int N, float lambda, float *P) {
	int cols[HANGPRINTER_MAX_ANCHORS] = { 0 };
	for (int j = 0; j < N; ++j) {
		cols[j] = j;
	}
	double S[HANGPRINTER_MAX_ROWS * HANGPRINTER_MAX_ROWS];
	factor_gram(A, M, N, cols, N, lambda, S);
	for (int c = 0; c < N; ++c) {
		double col[HANGPRINTER_MAX_ROWS], B[HANGPRINTER_MAX_ROWS];
		for (int r = 0; r < M; ++r) {
			col[r] = A[r * N + c];
		}
		chol_solve(S, M, col, B);
		for (int r = 0; r < N; ++r) {
			double Mrc = 0.0f;
			for (int k = 0; k < M; ++k) {
				Mrc += A[k * N + r] * B[k];
			}
			P[r * N + c] = (r == c ? 1.0f : 0.0f) - Mrc;
		}
	}
}

static inline void proj_nullspace(const float *P, int N, const float *v, float *out) {
	for (int r = 0; r < N; ++r) {
		double acc = 0.0f;
		for (int c = 0; c < N; ++c) {
			acc += P[r * N + c] * v[c];
		}
		out[r] = acc;
	}
}

static inline void applyA(const float* A, int N, const float* T, float res[3])
{
	float fx = 0.0F;
	float fy = 0.0F;
	float fz = 0.0F;
	for (int j = 0; j < N; ++j){
		fx += A[0*N + j]*T[j];
		fy += A[1*N + j]*T[j];
		fz += A[2*N + j]*T[j];
	}
	res[0] = fx;
	res[1] = fy;
	res[2] = fz;
}

static inline bool chol_decompose(double *G, int k) {
	const float eps = 1e-7;
	for (int i = 0; i < k; ++i) {
		for (int j = 0; j <= i; ++j) {
			double s = G[i * k + j];
			for (int p = 0; p < j; ++p) {
				s -= G[i * k + p] * G[j * k + p];
			}
			if (i == j) {
				if (s <= eps) {
					s = eps;
				}
				G[i * k + j] = std::sqrt(s);
			} else {
				G[i * k + j] = s / G[j * k + j];
			}
		}
		for (int j = i + 1; j < k; ++j) {
			G[i * k + j] = 0.0;
		}
	}
	return true;
}

static inline void chol_solve(const double *L, int k, const double *b, double *x) {
	double y[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
	for (int i = 0; i < k; ++i) {
		double s = b[i];
		for (int p = 0; p < i; ++p) {
			s -= L[i * k + p] * y[p];
		}
		y[i] = s / L[i * k + i];
	}
	std::fill_n(x, k, 0.0);
	for (int i = k - 1; i >= 0; --i) {
		double s = y[i];
		for (int p = i + 1; p < k; ++p) {
			s -= L[p * k + i] * x[p];
		}
		x[i] = s / L[i * k + i];
	}
}

// Smallest tensions within [L, U] that balance the force and optional moment
// equations A T = F. Minimizes |A T - F|^2 + lambda |T|^2 for a small lambda
// with an active-set method. Every solve is of the M x M system
// A_f A_f^T + lambda I over the free tensions, which stays well conditioned
// however small lambda is, and the bound multipliers T_i - a_i^T y are in
// Newton, so tol is too.
static inline void solve_box_min_norm(const float *A, int M, int N, const float *Fext, float lambda, const float *L, const float *U, int max_iters, float tol, float *t) {
	bool isFree[HANGPRINTER_MAX_ANCHORS];
	int cols[HANGPRINTER_MAX_ANCHORS] = { 0 };
	double S[HANGPRINTER_MAX_ROWS * HANGPRINTER_MAX_ROWS];
	double r[HANGPRINTER_MAX_ROWS], y[HANGPRINTER_MAX_ROWS];

	// Start from the unbounded solution, clamped into the bounds
	for (int i = 0; i < N; ++i) {
		cols[i] = i;
	}
	factor_gram(A, M, N, cols, N, lambda, S);
	double rhs[HANGPRINTER_MAX_ROWS];
	for (int row = 0; row < M; ++row) rhs[row] = Fext[row];
	chol_solve(S, M, rhs, y);
	for (int i = 0; i < N; ++i) {
		t[i] = 0.0f;
		for (int row = 0; row < M; ++row) {
			t[i] += A[row * N + i] * y[row];
		}
		isFree[i] = t[i] > L[i] && t[i] < U[i];
		if (t[i] <= L[i]) {
			t[i] = L[i];
		} else if (t[i] >= U[i]) {
			t[i] = U[i];
		}
	}

	int released = -1;
	for (int it = 0; it < max_iters; ++it) {
		int k = 0;
		for (int i = 0; i < N; ++i) {
			if (isFree[i]) {
				cols[k++] = i;
			}
		}
		for (int row = 0; row < M; ++row) {
			r[row] = Fext[row];
			for (int i = 0; i < N; ++i) {
				if (!isFree[i]) {
					r[row] -= double(A[row * N + i]) * t[i];
				}
			}
		}
		factor_gram(A, M, N, cols, k, lambda, S);
		chol_solve(S, M, r, y);

		// Move the free tensions towards their optimum, stopping at the
		// first bound that gets in the way
		double alpha = 1.0f;
		int blocking = -1;
		double blockingBound = 0.0f;
		double step[HANGPRINTER_MAX_ANCHORS];
		for (int p = 0; p < k; ++p) {
			const int i = cols[p];
			double target = 0.0f;
			for (int row = 0; row < M; ++row) {
				target += A[row * N + i] * y[row];
			}
			step[p] = target - t[i];
			const double bound = step[p] > 0.0f ? U[i] : L[i];
			if (step[p] != 0.0f && (bound - t[i]) / step[p] < alpha) {
				alpha = (bound - t[i]) / step[p];
				blocking = i;
				blockingBound = bound;
			}
		}
		if (alpha < 0.0f) {
			alpha = 0.0f;
		}
		for (int p = 0; p < k; ++p) {
			t[cols[p]] += alpha * step[p];
		}
		if (blocking >= 0) {
			t[blocking] = blockingBound;
			isFree[blocking] = false;
			// A released lower bound may legitimately reach the upper bound
			// (or vice versa); continue optimizing the remaining tensions.
			continue;
		}

		// The free tensions are optimal. Release the bound tension that
		// most wants to move into its range, if any.
		double worst = tol;
		released = -1;
		for (int i = 0; i < N; ++i) {
			if (isFree[i] || U[i] <= L[i]) {
				continue;
			}
			double mu = t[i];
			for (int row = 0; row < M; ++row) {
				mu -= A[row * N + i] * y[row];
			}
			const double want = t[i] <= L[i] ? -mu : mu;
			if (want > worst) {
				worst = want;
				released = i;
			}
		}
		if (released < 0) {
			break;
		}
		isFree[released] = true;
	}
}


void HangprinterKinematics::StaticForcesTikhonov(
	const float mover[3],
	const StaticForcesConfig &cfg,
	StaticForcesResult &out) const noexcept
{
	float *T = out.tensions;
	const bool hasAttachments = invAttachmentRadius > 0.0F;
	const int M = hasAttachments ? 6 : 3;
	const float lambda = hasAttachments ? cfg.lambdaMoments : cfg.lambda;
	float A[HANGPRINTER_MAX_ROWS * HANGPRINTER_MAX_ANCHORS] = {0.0f};
	float exits[HANGPRINTER_MAX_ANCHORS][3];
	LineExits(mover, exits);
	if (hasAttachments) {
		build_wrench_matrix(mover, exits, attachments, invAttachmentRadius, numAnchors, A);
	} else {
		build_direction_matrix(mover, exits, numAnchors, A);
	}

	// Requested force, followed by the requested moment (always zero)
	float wrench[HANGPRINTER_MAX_ROWS] = { 0.0F };
	for (size_t i = 0; i < numAnchors; ++i) {
		T[i] = 0.0f;
	}

	if (!cfg.ignoreGravity) {
		wrench[2] = cfg.massKg * cfg.g;
		solve_min_norm_T(A, M, numAnchors, wrench, lambda, T);
	}
	out.requestedForce[0] = wrench[0];
	out.requestedForce[1] = wrench[1];
	out.requestedForce[2] = wrench[2];

    // Tmin is a soft target in Tikhonov; only zero and Tmax are hard limits.
	if (!cfg.ignorePretension) {
		float P[HANGPRINTER_MAX_ANCHORS * HANGPRINTER_MAX_ANCHORS] = {0.0f};
		build_null_projector(A, M, numAnchors, lambda, P);
		for (int it = 0; it < cfg.maxItersTarget; ++it) {
			float gradient[HANGPRINTER_MAX_ANCHORS] = {0.0f};
			for (size_t i = 0; i < numAnchors; ++i) {
				float target_grad = 0.1f * (T[i] - (cfg.Tmin ? cfg.Tmin[i] : 0.0f));
				if (cfg.Tmax && T[i] > cfg.Tmax[i]) {
					target_grad += T[i] - cfg.Tmax[i];
				}
				if (cfg.Tmin && T[i] < cfg.Tmin[i]) {
					target_grad += T[i] - cfg.Tmin[i];
				}
				gradient[i] = target_grad;
			}
			float d[HANGPRINTER_MAX_ANCHORS] = {0.0f};
			proj_nullspace(P, numAnchors, gradient, d);
			float dn = 0.0f;
			for (size_t i = 0; i < numAnchors; ++i) {
				dn += d[i] * d[i];
			}
			if (dn < cfg.tol * cfg.tol) {
				break;
			}
			for (size_t i = 0; i < numAnchors; ++i) {
				T[i] -= cfg.stepDamp * d[i];
			}
		}
	}
	for (size_t i = 0; i < numAnchors; ++i) {
		if (T[i] < 0.0f) {
			T[i] = 0.0f;
		}
		if (cfg.Tmax && T[i] > cfg.Tmax[i]) {
			T[i] = cfg.Tmax[i];
		}
	}

	applyA(A, numAnchors, T, out.achievedForce);
	out.residual[0] = out.requestedForce[0] - out.achievedForce[0];
	out.residual[1] = out.requestedForce[1] - out.achievedForce[1];
	out.residual[2] = out.requestedForce[2] - out.achievedForce[2];

	out.supportedGravityFrac = 0.0f;
	if (!cfg.ignoreGravity && out.requestedForce[2] > 1e-9f) {
		out.supportedGravityFrac = out.achievedForce[2] / out.requestedForce[2];
	}
}

void HangprinterKinematics::StaticForcesQp(
	const float mover[3],
	const StaticForcesConfig &cfg,
	StaticForcesResult &out) const noexcept
{
	float *T = out.tensions;
	const bool hasAttachments = invAttachmentRadius > 0.0F;
	float A[HANGPRINTER_MAX_ROWS * HANGPRINTER_MAX_ANCHORS] = {0.0f};
	float exits[HANGPRINTER_MAX_ANCHORS][3];
	LineExits(mover, exits);
	if (hasAttachments) {
		build_wrench_matrix(mover, exits, attachments, invAttachmentRadius, numAnchors, A);
	} else {
		build_direction_matrix(mover, exits, numAnchors, A);
	}

	// Requested force, followed by the requested moment (always zero)
	float wrench[HANGPRINTER_MAX_ROWS] = { 0.0F };
	if (!cfg.ignoreGravity) {
		wrench[2] = cfg.massKg * cfg.g;
	}
	out.requestedForce[0] = wrench[0];
	out.requestedForce[1] = wrench[1];
	out.requestedForce[2] = wrench[2];

	float L[HANGPRINTER_MAX_ANCHORS];
	float U[HANGPRINTER_MAX_ANCHORS];
	std::fill_n(L, numAnchors, 0.0);
	std::fill_n(U, numAnchors, std::numeric_limits<float>::infinity());
	for (size_t i = 0; i < numAnchors; ++i) {
		const float li = cfg.ignorePretension ? 0.0 : (cfg.Tmin ? cfg.Tmin[i] : 0.0);
		float ui = (cfg.Tmax ? cfg.Tmax[i] : std::numeric_limits<float>::infinity());
		if (ui < li) {
			ui = li;
		}
		L[i] = li;
		U[i] = ui;
	}

	solve_box_min_norm(A, hasAttachments ? 6 : 3, numAnchors, wrench,
		hasAttachments ? cfg.lambdaMoments : cfg.lambda, L, U,
		cfg.maxItersTarget, cfg.tol, T);

	applyA(A, numAnchors, T, out.achievedForce);
	out.residual[0] = out.requestedForce[0] - out.achievedForce[0];
	out.residual[1] = out.requestedForce[1] - out.achievedForce[1];
	out.residual[2] = out.requestedForce[2] - out.achievedForce[2];
	out.supportedGravityFrac = 0.0f;
	if (!cfg.ignoreGravity && out.requestedForce[2] > 1e-9f) {
		out.supportedGravityFrac = out.achievedForce[2] / out.requestedForce[2];
	}
}

#endif // SUPPORT_HANGPRINTER

// End
