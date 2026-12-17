#include "SourceCoverage.h"
#include "ParseUtils.h"
#include <QJsonArray>
#include <algorithm>

namespace {
const QString B="http://www.example.org/BrepPMIOnt/brep#";
QString local(const QString& iri){return iri.startsWith(B)?iri.mid(B.size()):iri;}
QJsonArray sorted(const QSet<QString>& values){QStringList list=values.values();list.sort();QJsonArray a;for(const auto& v:list)a.append(v);return a;}
bool isRoot(const QSet<QString>& types){for(const auto& t:types)if(t=="Face"||t=="ClosedShell"||t=="OpenShell"||t=="Solid")return true;return false;}
}
void SourceCoverage::capture(const SparqlResult& inventory,const SparqlResult& references){
    types.clear();links.clear();referenced.clear();structureIssues=QJsonArray();
    QMap<QString,QSet<QString>> orders,membership;
    QSet<QString> seenOrders;
    for(const auto& row:inventory){
        const auto id=row.value("u");if(id.isEmpty())continue;
        types[id].insert(local(row.value("type")));
        if(row.value("order").isEmpty()||!types[id].contains("EdgeLoop"))continue;
        const QString key=id+QChar(0)+row.value("order");if(seenOrders.contains(key))continue;seenOrders.insert(key);
        const auto order=ParseUtils::parseList(row.value("order"));
        orders[id];
        for(int i=0;i<order.size();i++){
            // Match the builder's normalized local-ID convention exactly.
            const QString target=ParseUtils::nsOf(id)+order[i];
            links.append({id,"edgeOrder",target,i});referenced.insert(target);orders[id].insert(target);
        }
    }
    QSet<QString> seenReferences;
    for(const auto& row:references){
        const auto owner=row.value("u"),target=row.value("target"),relation=local(row.value("relation"));
        if(owner.isEmpty()||target.isEmpty())continue;
        if(!row.value("targetType").isEmpty())types[target].insert(local(row.value("targetType")));
        const QString key=owner+QChar(0)+relation+QChar(0)+target;
        if(seenReferences.contains(key))continue;seenReferences.insert(key);
        links.append({owner,relation,target,-1});referenced.insert(target);
        if(relation=="hasOrientedEdge")membership[owner].insert(target);
    }
    // Sets compare membership only; order/repetitions remain in individual links.
    for(auto it=orders.cbegin();it!=orders.cend();++it)if(membership.contains(it.key())&&membership[it.key()]!=it.value())
        structureIssues.append(QJsonObject{{"id",it.key()},{"code","order-membership-mismatch"},{"orderedMembers",sorted(it.value())},{"linkedMembers",sorted(membership[it.key()])}});
}
QJsonObject SourceCoverage::assess(const QSet<QString>& available,const QJsonArray& unavailable,
                                 const QMap<QString,QStringList>& interpreted) const{
    QSet<QString> ids=referenced,roots;QMap<QString,QString> reasons;
    for(auto it=types.cbegin();it!=types.cend();++it){ids.insert(it.key());if(isRoot(it.value()))roots.insert(it.key());}
    for(const auto& v:unavailable){const auto o=v.toObject();reasons[o.value("id").toString()]=o.value("reason").toString();}
    QMap<QString,QSet<QString>> children,parents;
    QJsonArray dependencyRows;
    for(const auto& link:links){
        ids.insert(link.owner);children[link.owner].insert(link.target);parents[link.target].insert(link.owner);
        QJsonObject row{{"owner",link.owner},{"relation",link.relation},{"target",link.target}};
        if(link.occurrence>=0)row["occurrenceIndex"]=link.occurrence;dependencyRows.append(row);
    }
    QSet<QString> required;QStringList work=roots.values();
    while(!work.isEmpty()){const auto id=work.takeLast();if(required.contains(id))continue;required.insert(id);for(const auto& c:children[id])work.append(c);}
    QSet<QString> missing,affected;
    for(const auto& id:ids)if(!available.contains(id)&&!interpreted.contains(id))missing.insert(id);
    work=missing.values();for(const auto& v:structureIssues)work.append(v.toObject().value("id").toString());
    while(!work.isEmpty()){const auto id=work.takeLast();if(affected.contains(id))continue;affected.insert(id);for(const auto& p:parents[id])work.append(p);}
    QJsonArray entities,issues=structureIssues;int requiredMissing=0,unusedMissing=0,requiredMissingRepresentations=0;
    QStringList orderedIds=ids.values();orderedIds.sort();
    for(const auto& id:orderedIds){
        const bool binding=available.contains(id),needed=required.contains(id),declared=!types.value(id).isEmpty();
        QJsonObject row{{"id",id},{"declaredTypes",sorted(types.value(id))},{"sourceDefinitionTyped",declared},{"nativeBindingAvailable",binding},{"requiredByCatalogRoots",needed},{"dependencyState",affected.contains(id)?"incomplete":"available"}};
        if(!binding){
            if(needed)requiredMissing++;else unusedMissing++;
            if(interpreted.contains(id)){
                row["bindingState"]="interpreted-natural-boundary";
                row["representationState"]="available";
                row["representedBy"]=QJsonArray::fromStringList(interpreted.value(id));
                entities.append(row);continue;
            }
            row["bindingState"]=declared?"unavailable-native-representation":"unresolved-reference";
            const QString reason=reasons.value(id,declared?"Typed source definition has no verified native binding; unsupported, failed or excluded representations remain distinct from malformed data":"Referenced identifier has no inventoried type or verified native binding");
            row["reason"]=reason;
            issues.append(QJsonObject{{"id",id},{"code",declared?"unavailable-native-representation":"unresolved-reference"},{"requiredByCatalogRoots",needed},{"reason",reason}});
            if(needed)requiredMissingRepresentations++;
        }else row["bindingState"]="available";
        entities.append(row);
    }
    QSet<QString> incompleteRoots=roots;incompleteRoots.intersect(affected);
    QJsonObject result{{"profile","source-topology-coverage-1"},{"scope","Explicit canonical topology inventory, ordered occurrences, required reference links and native binding availability; not geometric fidelity, scalar validity, PMI or source-owned solid certification"},
        {"state",roots.isEmpty()?"unestablished":incompleteRoots.isEmpty()?"complete":"incomplete"},
        {"geometricFidelity","not-assessed"},{"sourceOwnedAssemblyCoverage","unestablished"},
        {"structuralValidation","Declared reference links and order membership only; scalar values, relation cardinalities and alternative representation contracts are not validated"},
        {"catalogRoots",sorted(roots)},{"incompleteRoots",sorted(incompleteRoots)},{"incompleteIds",sorted(affected)},
        {"entityCount",ids.size()},{"requiredMissingBindings",requiredMissing},{"unusedMissingBindings",unusedMissing},
        {"entities",entities},{"dependencies",dependencyRows},{"issues",issues}};
    if(!interpreted.isEmpty()){
        result["requiredMissingRepresentations"]=requiredMissingRepresentations;
        result["interpretedBoundaryCount"]=interpreted.size();
    }
    return result;
}
