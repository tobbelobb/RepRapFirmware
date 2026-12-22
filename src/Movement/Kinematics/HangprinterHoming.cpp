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
constexpr uint32_t HomingSendMillis = 5;

// An emergency stop can come from another task, in the middle of anything the main task does here
static Mutex homingMutex;
static bool homingMutexCreated = false;
static volatile bool emergencyStopped = false;

struct HangprinterKinematics::Homing
{
	hph_config config;
	hph_state state;
	DriverId drivers[HANGPRINTER_MAX_ANCHORS];
	float payoutSign[HANGPRINTER_MAX_ANCHORS];			// +1 if the drive's encoder counts up when line is paid out
	float torquePerNewton[HANGPRINTER_MAX_ANCHORS];		// signed so that it winds line in
	float raw[HANGPRINTER_MAX_ANCHORS];					// last encoder readings, motor turns
	uint32_t lastTick;
	bool torqueMode;
};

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
	homing = new Homing;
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
	homing->torqueMode = false;
	homing->lastTick = millis() - HomingTickMillis;
	return GCodeResult::ok;
}

// Ask all drives at once where their motors are. Fills in what they answer, in motor turns. Returns false if any is silent.
bool HangprinterKinematics::ReadAllEncoders(float motorTurns[], const StringRef& reply) const noexcept
{
	const Move& move = reprap.GetMove();
	CanMessageBuffer *buf = CanInterface::ODrive::PrepareSimpleMessage(move.GetAxisDriversConfig(0).driverNumbers[0], reply);
	if (buf == nullptr)
	{
		return false;
	}

	CanId expected[HANGPRINTER_MAX_ANCHORS];
	uint32_t missing = 0;
	CanInterface::ODrive::FlushCanReceiveHardware();
	for (size_t i = 0; i < numAnchors; ++i)
	{
		expected[i] = CanInterface::ODrive::ArbitrationId(move.GetAxisDriversConfig(i).driverNumbers[0], CANSimple::MSG_GET_ENCODER_ESTIMATES);
		buf->id = expected[i];
		buf->dataLength = 0;
		buf->remote = true;
		(void)CanInterface::SendPlainMessageNoFree(buf, HomingSendMillis);
		missing |= 1u << i;
	}

	const uint32_t start = millis();
	while (missing != 0)
	{
		const uint32_t waited = millis() - start;
		if (waited >= HomingReplyMillis || !CanInterface::ReceivePlainMessage(buf, HomingReplyMillis - waited))
		{
			break;
		}
		for (size_t i = 0; i < numAnchors; ++i)
		{
			if (buf->id == expected[i] && !buf->remote && buf->dataLength == 8 && std::isfinite(LoadLEF32(buf->msg.raw)))
			{
				motorTurns[i] = LoadLEF32(buf->msg.raw);
				missing &= ~(1u << i);
			}
		}
	}
	CanMessageBuffer::Free(buf);

	for (size_t i = 0; i < numAnchors; ++i)
	{
		if ((missing & (1u << i)) != 0)
		{
			reply.printf("no encoder reading from ODrive %u (motor %c)", (unsigned int)move.GetAxisDriversConfig(i).driverNumbers[0].boardAddress, ANCHOR_CHARS[i]);
			return false;
		}
	}
	return true;
}

// Take one step of the search if it is time for one. Returns notFinished until the nozzle is found. Then the motors hold it
// still, and the caller must declare machinePos as its position.
GCodeResult HangprinterKinematics::ContinueHoming(float machinePos[3], const StringRef& reply) noexcept
{
	MutexLocker lock(homingMutex);
	if (homing == nullptr || emergencyStopped)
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

	String<StringLength100> why;
	if (!ReadAllEncoders(homing->raw, why.GetRef()) || emergencyStopped)
	{
		StopHoming();
		reply.printf("Homing failed: %s", why.c_str());
		return GCodeResult::error;
	}
	float turns[HPH_MAX_LINES] = { 0.0F };
	for (size_t i = 0; i < numAnchors; ++i)
	{
		turns[i] = homing->raw[i] * homing->payoutSign[i];
	}

	switch (hph_tick(&homing->state, turns, passed))
	{
	case HPH_RUNNING:
		{
			const bool enterTorqueMode = !homing->torqueMode;
			homing->torqueMode = true;
			for (size_t i = 0; i < numAnchors; ++i)
			{
				if (SendODrive3Torque(homing->drivers[i], homing->state.force[i] * homing->torquePerNewton[i], enterTorqueMode,
										why.GetRef(), HomingSendMillis) != GCodeResult::ok)
				{
					StopHoming();
					reply.printf("Homing failed: %s", why.c_str());
					return GCodeResult::error;
				}
			}
		}
		return GCodeResult::notFinished;

	case HPH_DONE:
		// Hold the motors where they were when the position was worked out. A drive that still answers after that has also
		// seen the messages before
		if (float after[HANGPRINTER_MAX_ANCHORS]; !HoldHomingMotors(why.GetRef()) || !ReadAllEncoders(after, why.GetRef()))
		{
			StopHoming();
			reply.printf("Homing failed: %s", why.c_str());
			return GCodeResult::error;
		}
		memcpyf(machinePos, homing->state.pos, 3);
		PrepareForHomedPosition(machinePos, homing->state.tension);
		reply.printf("Found the nozzle at X%.1f Y%.1f Z%.1f%s after %.1f s, to about %.1f mm",
						(double)machinePos[0], (double)machinePos[1], (double)machinePos[2], (homing->state.touched) ? " on the bed" : "",
						(double)((float)homing->state.ticks * HPH_TICK_S),
						(double)(homing->state.spread * max<float>(homing->state.fit_rms, 0.05F)));
		DeleteObject(homing);
		return GCodeResult::ok;

	case HPH_FAILED:
	default:
		reply.printf("Homing failed: %s", HomingErrorText(homing->state.error));
		StopHoming();
		return GCodeResult::error;
	}
}

// Take the motors out of torque mode. Each one holds the position that its drive last reported.
bool HangprinterKinematics::HoldHomingMotors(const StringRef& reply) const noexcept
{
	bool ok = true;
	for (size_t i = 0; i < numAnchors; ++i)
	{
		ok = HoldODrive3At(homing->drivers[i], homing->raw[i], reply, HomingSendMillis) == GCodeResult::ok && ok;
	}
	return ok;
}

// Stop searching. Motors that were pulling hold their position instead.
void HangprinterKinematics::StopHoming() noexcept
{
	if (homing != nullptr && !emergencyStopped)
	{
		MutexLocker lock(homingMutex);
		if (homing->torqueMode)
		{
			String<StringLength100> dummy;
			(void)ReadAllEncoders(homing->raw, dummy.GetRef());
			(void)HoldHomingMotors(dummy.GetRef());
		}
		DeleteObject(homing);
	}
}

// Like StopHoming, but without waiting for answers, and for good. Any task may call this. The main task may be in the middle
// of ContinueHoming, so leave the data in place.
void HangprinterKinematics::EmergencyStopHoming() noexcept
{
	if (homing != nullptr)
	{
		emergencyStopped = true;
		MutexLocker lock(homingMutex);
		if (homing != nullptr && homing->torqueMode)
		{
			String<StringLength100> dummy;
			(void)HoldHomingMotors(dummy.GetRef());
		}
	}
}

// The nozzle has been found and the caller is about to declare its position. Take the stretch that is in the lines now into
// account, whatever M666 F says. The next move then leaves in the lines what M666 F, S and T ask for: with F0 that is the
// home tension (M666 T), or, if none is configured, the lowest tension that holds the nozzle still.
void HangprinterKinematics::PrepareForHomedPosition(const float machinePos[3], const float tension[]) noexcept
{
	homeForceFromHoming = true;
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
	if (IsSpoolHistoryTracked())
	{
		// Some line was wound anew, and how tight is not known
		hp_physics_state_set_uncertain(&plannedState, 1);
		hp_physics_state_set_uncertain(&executedState, 1);
	}

	// Like the correction for the flex model's forces, but for the forces that are there
	float lengths[HANGPRINTER_MAX_ANCHORS], corrections[HANGPRINTER_MAX_ANCHORS], modelForces[HANGPRINTER_MAX_ANCHORS];
	RoutedLengths(machinePos, lengths);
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

// The nozzle is at the origin: make the present encoder readings the reference for M569.3
GCodeResult HangprinterKinematics::ReferenceEncodersAtOrigin(const StringRef& reply) noexcept
{
	float motorTurns[HANGPRINTER_MAX_ANCHORS];
	String<StringLength100> why;
	if (!ReadAllEncoders(motorTurns, why.GetRef()))
	{
		reply.printf("Homing failed: %s", why.c_str());
		return GCodeResult::error;
	}
	for (size_t i = 0; i < numAnchors; ++i)
	{
		(void)SetEncoderReference(reprap.GetMove().GetAxisDriversConfig(i).driverNumbers[0], motorTurns[i]);
	}
	return GCodeResult::ok;
}

#endif
