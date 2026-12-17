#pragma once
#include "GeometryHierarchy.h"
#include <vector>

// All objects and roots are borrowed for the duration of one query-owned call.
struct BrepOperand {
    const GeometryObject* object;
    const TopoDS_Shape* root;
    const MaterialModel* material=nullptr;
};
class BrepOperations {
public:
    static QJsonObject evaluate(const QString& operation,
                               const std::vector<BrepOperand>& operands,
                               double radiusFactor=1.0);
};
