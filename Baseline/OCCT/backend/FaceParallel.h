#pragma once
#include <TopoDS_Face.hxx>

// Certified normal-offset carrier family; face sense and trim overlap do not
// change membership. Shared implementation lives in ParallelRelation.
bool faceNormalParallel(const TopoDS_Face& first, const TopoDS_Face& second);
