/*
 * HangprinterHoming.cpp
 *
 * G28 for a Hangprinter with ODrives on the second CAN bus. The search itself, which works out where the nozzle is from
 * nothing but motor encoders and torque commands, is in hangprinter_homing.h. This file feeds it: it reads the drives,
 * sends them torques, and turns what was found into a declared position with a known amount of stretch in the lines.
 */

#include "HangprinterKinematics.h"

#if SUPPORT_HANGPRINTER && HANGPRINTER_DUAL_CAN

#include "hangprinter_homing.h"
#include "line_transforms.h"

#include <CAN/CanInterface.h>
#include <Movement/Move.h>
#include <Platform/RepRap.h>
#if RRF_HOST_BUILD
# include <HostTiming.h>
#endif

static_assert(HANGPRINTER_MAX_ANCHORS <= HPH_MAX_LINES);

constexpr uint32_t HomingTickMillis = (uint32_t)(HPH_TICK_S * 1000.0F + 0.5F);
constexpr uint32_t HomingReplyMillis = 10;				// ODrives answer within a millisecond or two
constexpr uint32_t HomingSendMillis = 2;				// how long to wait for room in the transmit FIFO
constexpr uint32_t HomingEmergencyMillis = 100;			// how long an emergency stop waits for the main task
constexpr float HomingMaxSlip = 0.05F;					// motor turns. More than this means that a motor does not hold its position

// An emergency stop can come from another task, in the middle of anything the main task does here
static Mutex homingMutex;
static bool homingMutexCreated = false;

struct HangprinterKinematics::Homing
{
	hph_config config;
	hph_state state;
	DriverId drivers[HANGPRINTER_MAX_ANCHORS];
	size_t numDrivers;
	float payoutSign[HANGPRINTER_MAX_ANCHORS];			// +1 if the drive's encoder counts up when line is paid out
	float torquePerNewton[HANGPRINTER_MAX_ANCHORS];		// signed so that it winds line in
	float turns[HANGPRINTER_MAX_ANCHORS];				// where the drives last said the motors are, and where they are told to hold
	float startTurns[HANGPRINTER_MAX_ANCHORS];			// payout turns at the first tick, where the strain storage tuning counts from
	uint32_t lastTick;
	unsigned int torqueRounds = 0;						// how many times the motors were told to pull
	bool torqueMode = false;							// may any motor be pulling?
	bool holding = false;
	CanMessageBuffer buf;								// our own, so that an emergency stop always has one

	bool Send(size_t i, uint8_t command, size_t length, const void *data) noexcept;
	bool SetTorque(size_t i, float force, bool enterTorqueMode) noexcept;
	bool HoldAll() noexcept;
	int ReadEncoders(float motorTurns[]) noexcept;
};

// Send a message to a drive, or a request if there is no data. Returns false if an older message had to be dropped for it,
// which means that nothing on the bus acknowledges them.
bool HangprinterKinematics::Homing::Send(size_t i, uint8_t command, size_t length, const void *data) noexcept
{
	buf.marker = 0;
	buf.extId = buf.fdMode = buf.useBrs = buf.reportInFifo = false;
	buf.id = CanInterface::ODrive::ArbitrationId(drivers[i], command);
	buf.remote = data == nullptr;
	buf.dataLength = length;
	if (data != nullptr)
	{
		memcpy(buf.msg.raw, data, length);
	}
	return CanInterface::SendPlainMessageNoFree(&buf, HomingSendMillis) == 0;
}

bool HangprinterKinematics::Homing::SetTorque(size_t i, float force, bool enterTorqueMode) noexcept
{
	const float torque_Nm = force * torquePerNewton[i];
	const uint32_t mode[2] = { CANSimple::CONTROL_MODE_TORQUE_CONTROL, CANSimple::INPUT_MODE_PASSTHROUGH };
	return Send(i, CANSimple::MSG_SET_INPUT_TORQUE, sizeof(torque_Nm), &torque_Nm)
		&& (!enterTorqueMode || Send(i, CANSimple::MSG_SET_CONTROLLER_MODES, sizeof(mode), mode));
}

// Let every motor hold the position in turns[]. Tries all of them, whatever happens. Says everything twice, because a message
// can get lost: a drive that misses its position jumps to an old one when the mode changes, and one that misses the mode goes
// on pulling.
bool HangprinterKinematics::Homing::HoldAll() noexcept
{
	bool ok = true;
	for (size_t i = 0; i < numDrivers; ++i)
	{
		const float position[2] = { turns[i], 0.0F };		// the second half is velocity and torque
		const uint32_t mode[2] = { CANSimple::CONTROL_MODE_POSITION_CONTROL, CANSimple::INPUT_MODE_PASSTHROUGH };
		ok = Send(i, CANSimple::MSG_SET_INPUT_POS, sizeof(position), position) && ok;
		ok = Send(i, CANSimple::MSG_SET_INPUT_POS, sizeof(position), position) && ok;
		ok = Send(i, CANSimple::MSG_SET_CONTROLLER_MODES, sizeof(mode), mode) && ok;
		ok = Send(i, CANSimple::MSG_SET_CONTROLLER_MODES, sizeof(mode), mode) && ok;
	}
	return ok;
}

// Ask all drives at once where their motors are. Fills in what they answer. Returns the number of the first drive that is
// silent, or -1 if all is well.
int HangprinterKinematics::Homing::ReadEncoders(float motorTurns[]) noexcept
{
	int silent = -1;
	uint32_t missing = 0;
	CanInterface::ODrive::FlushCanReceiveHardware();
	for (size_t i = 0; i < numDrivers; ++i)
	{
		if (!Send(i, CANSimple::MSG_GET_ENCODER_ESTIMATES, 0, nullptr) && silent < 0)
		{
			silent = (int)i;
		}
		missing |= 1u << i;
	}

	const uint32_t start = millis();
	while (missing != 0)
	{
		const uint32_t waited = millis() - start;
		if (waited >= HomingReplyMillis || !CanInterface::ReceivePlainMessage(&buf, HomingReplyMillis - waited))
		{
			break;
		}
		for (size_t i = 0; i < numDrivers; ++i)
		{
			const float value = LoadLEF32(buf.msg.raw);
			if (buf.id == CanInterface::ODrive::ArbitrationId(drivers[i], CANSimple::MSG_GET_ENCODER_ESTIMATES)
				&& !buf.remote && buf.dataLength == 8 && std::isfinite(value))
			{
				motorTurns[i] = value;
				missing &= ~(1u << i);
			}
		}
	}
	for (size_t i = 0; i < numDrivers && silent < 0; ++i)
	{
		if ((missing & (1u << i)) != 0)
		{
			silent = (int)i;
		}
	}
	return silent;
}

static const char *HomingErrorText(uint8_t error) noexcept
{
	switch (error)
	{
	case HPH_BAD_CONFIG:	return "check the anchors, M666 W (mover weight), I (min force) and X (max force)";
	case HPH_STUCK_SLACK:	return "a line kept winding in. Is one broken or loose?";
	case HPH_RUNAWAY:		return "the nozzle went much too far. Check M666 W (mover weight) and the motor directions";
	case HPH_NOT_MOVING:	return "the nozzle did not follow. Check M666 W (mover weight) and I (min force)";
	case HPH_NO_FIT:		return "the line movements do not match the configured anchors, spool radii or motor directions";
	case HPH_OBSTRUCTED:	return "the nozzle hit something above the bed near the origin";
	case HPH_TOO_LATE:		return "the firmware was too busy to watch the motors";
	default:				return "unknown error";
	}
}

// Start searching for the nozzle. The motors must stand still.
GCodeResult HangprinterKinematics::StartHoming(const StringRef& reply) noexcept
{
	if (!homingMutexCreated)
	{
		homingMutex.Create("Homing");
		homingMutexCreated = true;
	}
	MutexLocker lock(homingMutex);
	StopHoming();
	Move& move = reprap.GetMove();
	if (move.IsSimulating())
	{
		reply.copy("Hangprinter homing needs the real motors");
		return GCodeResult::error;
	}
	if (CanMessageBuffer *buf = CanInterface::ODrive::PrepareSimpleMessage(DriverId(), reply); buf == nullptr)
	{
		return GCodeResult::error;			// no CAN bus for ODrives
	}
	else
	{
		CanMessageBuffer::Free(buf);
	}
	homing = new Homing;
	homing->numDrivers = numAnchors;
	hph_config& c = homing->config;
	memset((void*)&c, 0, sizeof(c));
	c.n = (int)numAnchors;
	c.weight_N = moverWeight_kg * 9.81F;
	c.min_force = minForce_Newton[0];
	c.max_force = maxForce_Newton[0];
	c.ctx = this;
	c.lengths = [](const void *ctx, const float pos[3], float length[]) noexcept
				{ static_cast<const HangprinterKinematics*>(ctx)->RoutedLengths(pos, length); };

	const float holdPos[3] = { 0.0F, 0.0F, HPH_LANDING_Z };
	StaticForces(holdPos, c.hold_force);
	float nearest = printRadius;
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const DriverId driver = move.GetAxisDriversConfig(i).driverNumbers[0];
		if (driver.IsLocal())
		{
			reply.printf("Homing needs ODrives on the CAN bus, but motor %c is driven locally", ANCHOR_CHARS[i]);
			StopHoming();
			return GCodeResult::error;
		}
		// CANSimple has six bits for the address, and 63 means all drives
		bool badAddress = driver.boardAddress > 62;
		for (size_t j = 0; j < i; ++j)
		{
			badAddress = badAddress || homing->drivers[j].boardAddress == driver.boardAddress;
		}
		if (badAddress)
		{
			reply.printf("Homing needs one ODrive per motor, with addresses up to 62. Check %u (motor %c)", (unsigned int)driver.boardAddress, ANCHOR_CHARS[i]);
			StopHoming();
			return GCodeResult::error;
		}
		homing->drivers[i] = driver;
		homing->payoutSign[i] = move.GetDirectionValue(driver) ? 1.0F : -1.0F;
		const float gearing = (float)motorGearTeeth[i] / (float)spoolGearTeeth[i];
		homing->torquePerNewton[i] = -homing->payoutSign[i] * spoolRadii[i] * 0.001F * gearing / (float)mechanicalAdvantage[i];

		memcpyf(c.anchor[i], anchors[i], 3);
		c.origin_length[i] = distancesOrigin[i];
		// line = 2 r a + a^2 / k2 for a spool whose squared radius shrinks by k2 per mm of payout. See MotorStepsToRelativePayout
		c.mm_per_turn[i] = 2.0F * Pi * spoolRadii[i] * gearing / (float)mechanicalAdvantage[i];
		c.mm_per_turn2[i] = 0.25F * k2[i] * fsquare(c.mm_per_turn[i] / spoolRadii[i]);
		c.stretch0[i] = hp_total_span_extension(1.0F, SpringK(max<float>(guyWireLengths[i], 1.0F)),
												mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i]);
		c.stretch1[i] = (hp_total_span_extension(1.0F, SpringK(1000.0F * mechanicalAdvantage[i] + max<float>(guyWireLengths[i], 1.0F)),
												mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i]) - c.stretch0[i]) * 0.001F;
		// The motor and spool seen from the line. Only a ballpark figure is needed, to know how briskly to steer.
		constexpr float RotorInertia_kgm2 = 5.0e-5F;
		c.rotor_kg[i] = RotorInertia_kgm2 / fsquare(homing->torquePerNewton[i]);
		c.min_force = max<float>(c.min_force, minForce_Newton[i]);
		c.max_force = min<float>(c.max_force, maxForce_Newton[i]);
		if (hypotf(anchors[i][0], anchors[i][1]) > 1.0F)
		{
			nearest = min<float>(nearest, hypotf(anchors[i][0], anchors[i][1]));
		}
	}
	c.reach = 0.125F * nearest;
	hph_start(&homing->state, &c);
	if (homing->state.status == HPH_RUNNING)
	{
		StartStrainTuning(c.hold_force);
	}
	homing->lastTick = millis() - HomingTickMillis;
	return GCodeResult::ok;
}

// Take one step of the search if it is time for one. Returns notFinished until the nozzle is found. Then the motors hold it
// still, and the caller must declare machinePos as its position.
GCodeResult HangprinterKinematics::ContinueHoming(float machinePos[3], const StringRef& reply) noexcept
{
	MutexLocker lock(homingMutex);
	if (homing == nullptr || reprap.IsStopped())
	{
		reply.copy("Homing was interrupted");
		return GCodeResult::error;
	}
#if RRF_HOST_BUILD
	HostTiming::AdvanceStepClocks(MillisToStepClocks(HomingTickMillis));
	const uint32_t passed = 1;
#else
	const uint32_t passed = (millis() - homing->lastTick) / HomingTickMillis;
	if (passed == 0)
	{
		return GCodeResult::notFinished;
	}
	homing->lastTick += passed * HomingTickMillis;
#endif

	auto fail = [this, &reply](const char *text, int motor) noexcept -> GCodeResult
				{
					if (motor < 0)
					{
						reply.printf("Homing failed: %s", text);
					}
					else
					{
						reply.printf("Homing failed: %s ODrive %u (motor %c)", text, (unsigned int)homing->drivers[motor].boardAddress, ANCHOR_CHARS[motor]);
					}
					StopHoming();
					return GCodeResult::error;
				};

	float now[HPH_MAX_LINES] = { 0.0F };
	if (const int silent = homing->ReadEncoders(now); silent >= 0)
	{
		return fail("no encoder reading from", silent);
	}

	if (homing->holding)
	{
		// The motors have been told to hold their positions. How to ask a drive for its mode depends on its firmware, so check
		// that the motors stood still, and tell them once more before relying on it
		for (size_t i = 0; i < numAnchors; ++i)
		{
			if (fabsf(now[i] - homing->turns[i]) > HomingMaxSlip)
			{
				return fail("the motor does not hold its position:", (int)i);
			}
		}
		if (!homing->HoldAll())
		{
			return fail("messages to the ODrives got lost", -1);
		}
		if (reprap.IsStopped())
		{
			reply.copy("Homing was interrupted");
			return GCodeResult::error;
		}
		homing->torqueMode = false;
		const hph_state& found = homing->state;
		memcpyf(machinePos, found.pos, 3);
		PrepareForHomedPosition(machinePos, found.tension);
		reply.printf("Found the nozzle at X%.1f Y%.1f Z%.1f%s after %.1f s, to about %.1f mm",
						(double)machinePos[0], (double)machinePos[1], (double)machinePos[2], (found.touched) ? " on the bed" : "",
						(double)((float)found.ticks * HPH_TICK_S), (double)hph_expected_error(&found));
		return GCodeResult::ok;
	}

	float payoutTurns[HPH_MAX_LINES] = { 0.0F };
	for (size_t i = 0; i < numAnchors; ++i)
	{
		homing->turns[i] = now[i];
		payoutTurns[i] = now[i] * homing->payoutSign[i];
	}
	if (strainTuning)
	{
		// Record the rope each drum took in or let out since the last tick, at the pull it was told to keep up meanwhile. The
		// search then sees rest length: rope wound at a known pull counts at its real length
		float encMm[HPH_MAX_LINES] = { 0.0F }, restMm[HPH_MAX_LINES] = { 0.0F };
		for (size_t i = 0; i < numAnchors; ++i)
		{
			if (homing->state.ticks == 0)
			{
				homing->startTurns[i] = payoutTurns[i];
			}
			encMm[i] = (payoutTurns[i] - homing->startTurns[i]) * homing->config.mm_per_turn[i];
		}
		RecordStrainTuning(encMm, homing->state.force, restMm);
		for (size_t i = 0; i < numAnchors; ++i)
		{
			payoutTurns[i] = homing->startTurns[i] + restMm[i] / homing->config.mm_per_turn[i];
		}
	}
	switch (hph_tick(&homing->state, payoutTurns, passed))
	{
	case HPH_RUNNING:
		homing->torqueRounds++;
		for (size_t i = 0; i < numAnchors; ++i)
		{
			if (reprap.IsStopped())
			{
				reply.copy("Homing was interrupted");
				return GCodeResult::error;			// the task that stopped us takes care of the motors
			}
			homing->torqueMode = true;
			if (!homing->SetTorque(i, homing->state.force[i], homing->torqueRounds <= 2))
			{
				return fail("unable to send to", (int)i);
			}
		}
		return GCodeResult::notFinished;

	case HPH_DONE:
		// Hold the motors where they were when the position was worked out
		homing->holding = true;
		return (homing->HoldAll()) ? GCodeResult::notFinished : fail("messages to the ODrives got lost", -1);

	case HPH_FAILED:
	default:
		return fail(HomingErrorText(homing->state.error), -1);
	}
}

// Stop searching. Motors that were pulling hold their position instead.
void HangprinterKinematics::StopHoming() noexcept
{
	EndStrainTuning(false);
	if (homing != nullptr && !reprap.IsStopped())
	{
		MutexLocker lock(homingMutex);
		if (homing->torqueMode)
		{
			if (!homing->holding)
			{
				(void)homing->ReadEncoders(homing->turns);
			}
			(void)homing->HoldAll();
		}
		DeleteObject(homing);
	}
}

// Like StopHoming, but without waiting for answers. Any task may call this, after setting RepRap::stopped, which keeps the
// main task from starting the motors again. The main task may be in the middle of ContinueHoming, so leave the data in place.
void HangprinterKinematics::EmergencyStopHoming() noexcept
{
	if (homingMutexCreated)
	{
		MutexLocker lock(homingMutex, HomingEmergencyMillis);
		if (lock.IsAcquired() && homing != nullptr && homing->torqueMode)
		{
			(void)homing->HoldAll();
		}
	}
}

// The nozzle has been found and the caller is about to declare its position. Take the stretch that is in the lines now into
// account, whatever M666 F says. The next move then leaves in the lines what M666 F, S and T ask for: with F0 that is the
// home tension (M666 T), or, if none is configured, the lowest tension that holds the nozzle still.
void HangprinterKinematics::PrepareForHomedPosition(const float machinePos[3], const float tension[]) noexcept
{
	homeForceFromHoming = tightenedByHoming = true;
	for (size_t i = 0; i < numAnchors; ++i)
	{
		homeForceFromHoming = homeForceFromHoming && !(homeTension[i] > 0.0F);
	}
	if (homeForceFromHoming)
	{
		const float origin[3] = { 0.0F, 0.0F, 0.0F };
		StaticForces(origin, homeForce);
		UpdateHomeFlex();
	}
	float lengths[HANGPRINTER_MAX_ANCHORS], corrections[HANGPRINTER_MAX_ANCHORS], modelForces[HANGPRINTER_MAX_ANCHORS];
	RoutedLengths(machinePos, lengths);
	if (strainTuning)
	{
		// The history knows where each motor stands
		float declared[HANGPRINTER_MAX_ANCHORS];
		AlignStrainTuning(machinePos, tension, declared);
		for (size_t i = 0; i < numAnchors; ++i)
		{
			heldStretch[i] = homeFlex[i] - (declared[i] - hp_relative_payout(lengths[i], distancesOrigin[i], 0.0F));
		}
		heldStretchKnown = true;
		plannedStretchApplied = executedStretchApplied = true;
		return;
	}
	if (IsSpoolHistoryTracked())
	{
		// Some line was wound anew, and how tight is not known
		hp_physics_state_set_uncertain(&plannedState, 1);
		hp_physics_state_set_uncertain(&executedState, 1);
	}

	// Like the correction for the flex model's forces, but for the forces that are there
	PayoutCorrections(machinePos, corrections, nullptr, &plannedState);
	StaticForces(machinePos, modelForces);
	for (size_t i = 0; i < numAnchors; ++i)
	{
		const float springK = SpringK(lengths[i] * mechanicalAdvantage[i] + guyWireLengths[i]);
		heldStretch[i] = homeFlex[i] - corrections[i]
						+ hp_total_span_extension(tension[i], springK, mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i])
						- hp_total_span_extension(modelForces[i], springK, mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i]);
	}
	heldStretchKnown = true;
	plannedStretchApplied = executedStretchApplied = true;
}

// The nozzle is at the origin: make the present encoder readings the reference for M569.3. This ends the homing.
GCodeResult HangprinterKinematics::ReferenceEncodersAtOrigin(const StringRef& reply) noexcept
{
	MutexLocker lock(homingMutex);
	if (homing == nullptr || reprap.IsStopped())
	{
		EndStrainTuning(false);
		reply.copy("Homing was interrupted");
		return GCodeResult::error;
	}
	float now[HANGPRINTER_MAX_ANCHORS];
	const int silent = homing->ReadEncoders(now);
	if (reprap.IsStopped())
	{
		EndStrainTuning(false);
		reply.copy("Homing was interrupted");
		return GCodeResult::error;
	}
	if (silent < 0)
	{
		SetEncoderReferences(homing->drivers, now);
		EndStrainTuning(true);
	}
	else
	{
		reply.printf("Homing failed: no encoder reading from ODrive %u (motor %c)", (unsigned int)homing->drivers[silent].boardAddress, ANCHOR_CHARS[silent]);
	}
	StopHoming();
	return (silent < 0) ? GCodeResult::ok : GCodeResult::error;
}

#endif
