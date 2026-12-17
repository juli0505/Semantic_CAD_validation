#include "backend/SourceCoverage.h"
#include <QJsonArray>
#include <QJsonObject>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {
const QString B="http://www.example.org/BrepPMIOnt/brep#";
QString id(const char* name){return QString("http://example.org/coverage#")+name;}
int passed=0,failed=0;
void check(bool value,const char* label){if(value)++passed;else{++failed;std::cerr<<"FAIL "<<label<<'\n';}}
struct Graph {
    SparqlResult inventory,references;
    QSet<QString> available;
    void node(const char* name,const char* type,const char* order=""){
        inventory.append({{"u",id(name)},{"type",B+type},{"order",order}});available.insert(id(name));
    }
    void link(const char* owner,const char* relation,const char* target,const char* targetType=""){
        references.append({{"u",id(owner)},{"relation",B+relation},{"target",id(target)},
                           {"targetType",QString(targetType).isEmpty()?QString():B+targetType}});
    }
    void eraseDefinition(const char* name){
        for(int i=inventory.size()-1;i>=0;--i)if(inventory[i].value("u")==id(name))inventory.removeAt(i);
        for(int i=references.size()-1;i>=0;--i)if(references[i].value("u")==id(name))references.removeAt(i);
        available.remove(id(name));
    }
    QJsonObject assess(const QJsonArray& unavailable={})const{
        SourceCoverage coverage;coverage.capture(inventory,references);return coverage.assess(available,unavailable);
    }
};
// Independent topology: one solid/shell, Face A with outer+inner bounds, and sibling Face B.
// The outer loop uses oe0 twice: RDF membership is a set; ordered occurrences are not.
Graph complete(){
    Graph g;
    for(auto pair:{std::make_pair("solid","Solid"),std::make_pair("shell","ClosedShell"),std::make_pair("faceA","Face"),
                   std::make_pair("faceB","Face"),std::make_pair("outer","FaceBound"),std::make_pair("inner","FaceBound"),
                   std::make_pair("oe0","OrientedEdge"),std::make_pair("oe1","OrientedEdge"),std::make_pair("oeInner","OrientedEdge"),
                   std::make_pair("edgeOuter","Edge"),std::make_pair("edgeInner","Edge"),std::make_pair("vertex","Vertex"),std::make_pair("point","Point"),
                   std::make_pair("boundB","FaceBound"),std::make_pair("oeB","OrientedEdge"),std::make_pair("edgeB","Edge"),std::make_pair("vertexB","Vertex"),std::make_pair("pointB","Point")})
        g.node(pair.first,pair.second);
    g.node("loopOuter","EdgeLoop","['oe0','oe1','oe0']");g.node("loopInner","EdgeLoop","['oeInner']");
    g.node("loopB","EdgeLoop","['oeB']");
    g.link("solid","hasShell","shell");g.link("shell","hasFace","faceA");g.link("shell","hasFace","faceB");
    g.link("faceA","hasBound","outer");g.link("faceA","hasBound","inner");
    g.link("outer","hasLoop","loopOuter");g.link("inner","hasLoop","loopInner");
    g.link("loopOuter","hasOrientedEdge","oe0");g.link("loopOuter","hasOrientedEdge","oe1");
    g.link("loopInner","hasOrientedEdge","oeInner");
    g.link("oe0","refersToEdge","edgeOuter");g.link("oe1","refersToEdge","edgeOuter");g.link("oeInner","refersToEdge","edgeInner");
    for(const char* edge:{"edgeOuter","edgeInner"}){g.link(edge,"startVertex","vertex");g.link(edge,"endVertex","vertex");}
    g.link("vertex","hasVertexPoint","point");
    g.link("faceB","hasBound","boundB");g.link("boundB","hasLoop","loopB");g.link("loopB","hasOrientedEdge","oeB");
    g.link("oeB","refersToEdge","edgeB");g.link("edgeB","startVertex","vertexB");g.link("edgeB","endVertex","vertexB");
    g.link("vertexB","hasVertexPoint","pointB");return g;
}
QJsonObject entity(const QJsonObject& result,const char* name){
    for(const auto& value:result.value("entities").toArray())if(value.toObject().value("id").toString()==id(name))return value.toObject();
    check(false,"expected source identifier retained in ledger");return {};
}
bool listed(const QJsonObject& result,const char* field,const char* name){return result.value(field).toArray().contains(id(name));}
bool issue(const QJsonObject& result,const char* code){
    for(const auto& value:result.value("issues").toArray())if(value.toObject().value("code")==code)return true;return false;
}
}

int main(){try{
    const Graph full=complete();const auto good=full.assess();
    check(good.value("state")=="complete","complete source dependencies and bindings");
    check(good.value("requiredMissingBindings").toInt()==0,"complete graph has no required missing bindings");
    check(good.value("issues").toArray().isEmpty(),"matching repeated order and membership are consistent");
    for(const char* name:{"solid","shell","faceA","faceB","outer","inner","loopOuter","loopInner","oe0","oe1","oeInner","edgeOuter","edgeInner","vertex","point","boundB","loopB","oeB","edgeB","vertexB","pointB"}){
        const auto e=entity(good,name);
        check(e.value("nativeBindingAvailable").toBool(),"complete graph preserves each independently declared binding");
        check(e.value("requiredByCatalogRoots").toBool(),"complete graph reaches every requested topology dependency");
    }

    auto broken=full;broken.eraseDefinition("oeInner");const auto missing=broken.assess();
    check(missing.value("state")=="incomplete","missing referenced inner occurrence prevents completeness");
    for(const char* name:{"oeInner","loopInner","inner","faceA","shell","solid"})
        check(listed(missing,"incompleteIds",name),"missing occurrence propagates only toward dependent ancestors");
    for(const char* name:{"faceB","boundB","loopB","oeB","edgeB","vertexB","pointB","outer","loopOuter","oe0","oe1","edgeOuter","edgeInner","vertex","point"})
        check(!listed(missing,"incompleteIds",name),"independent siblings and available children remain unaffected");
    check(entity(missing,"oeInner").value("bindingState")=="unresolved-reference","undefined occurrence distinguished from unsupported typed object");
    check(!entity(missing,"oeInner").value("sourceDefinitionTyped").toBool(),"removed occurrence is not invented as a typed source definition");
    check(entity(missing,"faceA").value("nativeBindingAvailable").toBool(),"a surviving face binding is distinct from complete source dependencies");

    auto unused=full;unused.link("unusedOE","refersToEdge","unusedEdge");const auto orphan=unused.assess();
    check(orphan.value("state")=="complete","undefined unused edge/occurrence do not poison catalog roots");
    check(orphan.value("requiredMissingBindings").toInt()==0,"unused undefined objects are not required failures");
    check(orphan.value("unusedMissingBindings").toInt()==2,"both unused undefined identifiers remain diagnosed");
    check(!entity(orphan,"unusedEdge").value("requiredByCatalogRoots").toBool(),"unused edge classified outside root dependencies");

    Graph unsupported;unsupported.node("faceA","Face");unsupported.node("inner","FaceBound");
    unsupported.link("faceA","hasBound","inner");unsupported.link("inner","hasLoop","vertexLoop","VertexLoop");
    const auto vertexLoop=unsupported.assess();const auto vl=entity(vertexLoop,"vertexLoop");
    check(vertexLoop.value("state")=="incomplete","required unsupported loop prevents complete source binding");
    check(vl.value("sourceDefinitionTyped").toBool(),"optional targetType preserves actual typed unsupported definition");
    check(vl.value("bindingState")=="unavailable-native-representation","typed VertexLoop is unavailable, not malformed/undefined");
    check(!issue(vertexLoop,"unresolved-reference"),"typed unsupported loop does not produce an undefined-reference diagnosis");

    // assess receives verified bindings, not native kinds: a source Edge may bind to a complete split Wire.
    const auto split=full.assess();
    check(entity(split,"edgeOuter").value("bindingState")=="available","same canonical Edge ID remains available for verified split representation");
    check(split.value("state")=="complete","split representation does not by itself remove a source binding");

    QJsonArray occurrences;
    for(const auto& value:good.value("dependencies").toArray()){
        const auto d=value.toObject();if(d.value("owner")==id("loopOuter")&&d.value("relation")=="edgeOrder")occurrences.append(d);
    }
    check(occurrences.size()==3,"all ordered occurrences retained, including repeated oe0");
    for(int i=0;i<occurrences.size();i++){
        const auto d=occurrences[i].toObject();check(d.value("occurrenceIndex").toInt(-1)==i,"source occurrence indices preserve order");
        check(d.value("target")==id(i==1?"oe1":"oe0"),"ordered occurrence target matches independent source sequence");
    }
    auto mismatch=full;mismatch.link("loopOuter","hasOrientedEdge","oeInner");const auto badOrder=mismatch.assess();
    check(issue(badOrder,"order-membership-mismatch"),"order versus explicit membership discrepancy diagnosed");
    check(badOrder.value("state")=="incomplete","membership mismatch prevents completeness despite all bindings existing");
    check(listed(badOrder,"incompleteIds","faceA")&&!listed(badOrder,"incompleteIds","faceB"),"order mismatch follows source dependency ownership");

    SourceCoverage reused;reused.capture(mismatch.inventory,mismatch.references);reused.capture({},{});
    const auto empty=reused.assess({},{});
    check(empty.value("state")=="unestablished","reset to empty inventory does not certify completeness");
    check(empty.value("entityCount").toInt(-1)==0&&empty.value("dependencies").toArray().isEmpty(),"capture reset removes old definitions and references");
    check(empty.value("issues").toArray().isEmpty(),"capture reset removes old failure state");
    reused.capture(full.inventory,full.references);
    check(reused.assess(full.available,{}).value("state")=="complete","replacement capture restores independently complete graph");
    Graph rootless;rootless.node("edgeOuter","Edge");rootless.node("vertex","Vertex");rootless.link("edgeOuter","startVertex","vertex");
    const auto noRoot=rootless.assess();
    check(noRoot.value("state")=="unestablished","available rootless fragments are not whole-model completeness");
    check(noRoot.value("catalogRoots").toArray().isEmpty()&&noRoot.value("entityCount").toInt()==2,"rootless fragments remain inspectable");

    auto unavailable=full;unavailable.available.remove(id("edgeInner"));
    const QString reason="No native result after replacement history";
    const auto preserved=unavailable.assess(QJsonArray{QJsonObject{{"id",id("edgeInner")},{"reason",reason}}});
    check(entity(preserved,"edgeInner").value("reason")==reason,"existing native replacement-history reason preserved verbatim");
    check(entity(preserved,"edgeInner").value("bindingState")=="unavailable-native-representation","typed failed native binding remains distinct from undefined reference");
    check(!listed(preserved,"incompleteIds","vertex")&&!listed(preserved,"incompleteIds","point"),"parent native failure does not contaminate available geometric children");
    std::cout<<passed<<" passed; "<<failed<<" failed\n";return failed?1:0;
}catch(const std::exception& e){std::cerr<<"unexpected "<<e.what()<<'\n';return 2;}}
