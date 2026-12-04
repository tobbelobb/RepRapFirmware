#pragma once

// A batch runs synchronously on the thread calling RepRap::Spin(). Deferred
// commands execute on this thread too, after losing their original channel.
namespace HostPrintStatus
{
	enum class State { inactive, running, failed };
	inline thread_local State state = State::inactive;

	inline void Begin() noexcept { state = State::running; }

	inline void RecordFailure() noexcept
	{
		if (state == State::running)
		{
			state = State::failed;
		}
	}

	inline bool Finish() noexcept
	{
		const bool ok = state == State::running;
		state = State::inactive;
		return ok;
	}
}
