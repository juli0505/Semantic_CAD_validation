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

// Enable only after construction, for query-owned faces with immutable underlying
// topology and surfaces. Copies are uncached; shape replacement bypasses the slot.
void enableParallelFaceCache(GeometryObject& object);
// Positive-context exclusion: true means ordinary parallel cannot certify true.
// This is NOT a public parallel=false fact; unknown descriptors pass through.
bool rejectParallelCandidate(const GeometryObject& first,const GeometryObject& second);
