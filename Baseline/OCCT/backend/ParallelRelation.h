#pragma once
#include "GeometryHierarchy.h"
#include <string>

// Validated native role; throws for invalid or uncertified carriers. Roles are line,
// planarCurve and surface. Native-test hook only: not exposed through JNI and not used
// by reasoning (certifiedParallel itself rejects incompatible roles).
std::string parallelDomain(const GeometryObject& object);
// Certified carrier-family equality, independent of trim overlap and face sense.
// Near-but-distinct parameters and unsupported correspondences stay unresolved.
bool certifiedParallel(const GeometryObject& first,const GeometryObject& second);
