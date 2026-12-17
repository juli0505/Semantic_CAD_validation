#pragma once
#include "GeometryHierarchy.h"
#include <vector>

// All objects and roots are borrowed for the duration of one query-owned call.
struct BrepOperand {
    const GeometryObject* object;
    const TopoDS_Shape* root;
    const MaterialModel* material=nullptr;
    // A transferred face may have a different orientation in its owning solid.
    bool materialOrientationVerified=true;
    const SourceFaceBoundaries* sourceBoundaries=nullptr;
    // Paper configuration B1-B3: reuse intermediate results of deterministic functions of
    // this immutable object (currently the interior samples of connected). B0 leaves it false.
    bool reuseIntermediates=false;

    static BrepOperand fromSource(const GeometryObject& object, const TopoDS_Shape& root,
                                  const MaterialModel& material, const SourceFaceBoundaries& boundaries) {
        return {&object, &root, &material, true, &boundaries};
    }
};
class BrepOperations {
public:
    static QJsonObject evaluate(const QString& operation,
                               const std::vector<BrepOperand>& operands,
                               double radiusFactor=1.0, bool collectFacts=false);
};
