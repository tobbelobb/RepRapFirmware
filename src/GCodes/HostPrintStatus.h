#pragma once

// Batch status is owned by the host thread that calls RepRap::Spin().
namespace HostPrintStatus
{
    inline thread_local bool failed = false;
}
