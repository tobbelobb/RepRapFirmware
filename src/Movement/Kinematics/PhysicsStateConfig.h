#ifndef SRC_MOVEMENT_KINEMATICS_PHYSICSSTATECONFIG_H_
#define SRC_MOVEMENT_KINEMATICS_PHYSICSSTATECONFIG_H_

/*
 * Embedded RepRapFirmware compile-time profile for history-dependent Hangprinter
 * kinematics state. All RRF translation units must include this wrapper rather
 * than "physics_state.h" directly so struct layout matches across ODR boundaries.
 */
#define HP_SPOOL_MAX_COILS 64u
#define HP_SPOOL_COIL_SCALAR float
#define HP_PHYSICS_MAX_AXES 8u

#include "physics_state.h"

#endif /* SRC_MOVEMENT_KINEMATICS_PHYSICSSTATECONFIG_H_ */
