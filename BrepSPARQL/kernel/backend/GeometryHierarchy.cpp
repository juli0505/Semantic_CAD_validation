#include "GeometryHierarchy.h"
#include "ParallelRelation.h"
#include <TopoDS.hxx>
#include <BRep_Builder.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <Geom_Plane.hxx>
#include <QJsonDocument>
#include <QCryptographicHash>
#include <BRepCheck_Analyzer.hxx>
#include <sstream>
namespace {
QString type(const TopoDS_Shape& shape){static const char* names[]={"Compound","CompSolid","Solid","Shell","Face","Wire","Edge","Vertex","Shape"};return names[int(shape.ShapeType())];}
QString fingerprint(const TopoDS_Shape& shape){std::ostringstream stream;BRepTools::Write(shape,stream);return QCryptographicHash::hash(QByteArray::fromStdString(stream.str()),QCryptographicHash::Sha256).toHex();}
}
QJsonObject GeometryHierarchy::describe(bool fingerprints) const {
    QJsonArray result;
    for(const auto& pair:objects){const auto& n=*pair.second;QJsonObject row=n.properties;
        row["id"]=n.id;row["kind"]=n.kind;row["sourceId"]=n.sourceId;row["status"]=n.status;
        row["objectHandle"]=QString::number(quintptr(&n));
        if(!n.shape.IsNull()){row["shapeHandle"]=QString::number(quintptr(&n.shape));if(fingerprints)row["shapeSHA256"]=fingerprint(n.shape);row["orientation"]=int(n.shape.Orientation());}
        result.append(row);
    }
    return {{"objects",result},{"unavailable",unavailable},{"sourceCoverage",sourceCoverage}};
}
void GeometryHierarchy::index(BrepLoader& l,BrepQuerySource& source,const TopoDS_Shape& visible,
                              QMap<QString,TopoDS_Shape>* displayShapes){
    if(displayShapes)displayShapes->clear();
    objects.clear();material.regions.clear();unavailable=QJsonArray();TopTools_IndexedMapOfShape members;TopExp::MapShapes(visible,members);
    auto absent=[&](const QString& id,const QString& reason){unavailable.append(QJsonObject{{"id",id},{"sourceId",l._sourceIds.value(id)},{"reason",reason}});};
    auto node=[&](const QString& id,const QString& kind)->GeometryObject&{auto old=objects.find(id);if(old!=objects.end()){if(old->second->kind!=kind)throw std::runtime_error("Conflicting native entity types");return *old->second;}auto p=std::make_unique<GeometryObject>();p->id=id;p->kind=kind;p->sourceId=l._sourceIds.value(id);auto* raw=p.get();objects.emplace(id,std::move(p));return *raw;};
    auto resolved=[&](TopoDS_Shape shape){
        if(!l._faceContext.IsNull())shape=l._faceContext->Apply(shape);
        for(const auto& history:l._shellHistory)if(!shape.IsNull())shape=history->Apply(shape);
        return shape;
    };
    auto topology=[&](const QString& id,const TopoDS_Shape& value,bool traceMembership=true){
        if(objects.count(id))return;
        if(l._buildFailures.contains(id)){absent(id,l._buildFailures.value(id));return;}
        if(value.IsNull()){absent(id,"Source entity has no native result");return;}
        auto& n=node(id,type(value));
        n.shape=value;
        n.properties["inVisibleModel"]=members.Contains(value);
        bool verified=false;
        if(traceMembership){
            const auto counterpart=resolved(value);
            if(!counterpart.IsNull()){
                verified=members.Contains(counterpart);
                if(!verified){
                    TopoDS_Iterator part(counterpart);
                    verified=part.More();
                    for(;part.More()&&verified;part.Next())verified=members.Contains(part.Value());
                }
                // Only the viewer consumes repair history. Query operands retain their source shape.
                if(verified && displayShapes)displayShapes->insert(id,counterpart);
            }
        }
        if(displayShapes && !verified && members.Contains(value))displayShapes->insert(id,value);
        n.properties["allPartsVerifiedInVisibleModel"]=verified;
        if(value.ShapeType()==TopAbs_FACE){auto surface=BRep_Tool::Surface(TopoDS::Face(value));auto plane=Handle(Geom_Plane)::DownCast(surface);
            if(!plane.IsNull()){auto p=plane->Location();auto d=plane->Axis().Direction();n.properties["plane"]=QJsonArray{p.X(),p.Y(),p.Z(),d.X(),d.Y(),d.Z()};}
        }
    };
    topology(l._graphUri,visible,false);
    for(auto i=l._registry.cbegin();i!=l._registry.cend();++i)if(i.value().ShapeType()!=TopAbs_FACE)topology(i.key(),i.value(),i.value().ShapeType()!=TopAbs_SOLID);
    for(auto i=l._sourceFaceParts.cbegin();i!=l._sourceFaceParts.cend();++i){
        if(i.value().size()==1)topology(i.key(),i.value().first());
        else if(!i.value().isEmpty()){TopoDS_Compound parts;BRep_Builder builder;builder.MakeCompound(parts);for(const auto& p:i.value())builder.Add(parts,p);topology(i.key(),parts);}
    }
    boundaries.clear();
    for(auto f=l._af.cbegin();f!=l._af.cend();++f){
        auto& boundary=boundaries[f.key()];
        auto bounds=f->innerFaceBoundUris;
        bounds.prepend(f->outerFaceBoundUri);
        for(const auto& id:bounds){
            const auto bound=l._fb.constFind(id);
            if(bound==l._fb.cend()){boundary.complete=false;continue;}
            if(l._vertexLoops.contains(bound->edgeLoopUri))continue;
            const auto loop=l._loops.constFind(bound->edgeLoopUri);
            if(loop==l._loops.cend()||loop->isEmpty()){boundary.complete=false;continue;}
            for(const auto& use:*loop){
                const auto oe=l._oe.constFind(use);
                if(oe==l._oe.cend()){boundary.complete=false;continue;}
                auto edge=l._edgeHandles.value(oe->edgeCurveUri);
                if(!edge.IsNull()){
                    if(!l._ec.value(oe->edgeCurveUri).orientation)edge.Reverse();
                    if(!oe->orientation)edge.Reverse();
                    // Traversal in the oriented source face. Its same-sense flag
                    // already cancels the reversal used to insert its wire.
                    if(!bound->orientation)edge.Reverse();
                }
                boundary.occurrences[oe->edgeCurveUri].append(edge);
                const auto definition=l._ec.constFind(oe->edgeCurveUri);
                if(definition!=l._ec.cend()){
                    boundary.endpointVertices[oe->edgeCurveUri]=QStringList{definition->startVertexUri,definition->endVertexUri};
                    for(const auto& vertexId:{definition->startVertexUri,definition->endVertexUri}){
                        const auto vertex=l._vertexHandles.value(vertexId);
                        if(!vertex.IsNull())boundary.vertexPositions[vertexId]=BRep_Tool::Pnt(vertex);
                    }
                }
            }
        }
    }
    QMap<QString,QStringList> interpreted;
    QSet<QString> markerVertices;
    for(auto face=l._naturalBoundFaces.cbegin();face!=l._naturalBoundFaces.cend();++face){
        auto built=objects.find(face.key());
        if(built==objects.end()||built->second->shape.IsNull())continue;
        for(const auto& bound:face.value()){
            const auto loop=l._fb.value(bound).edgeLoopUri;
            interpreted[bound].append(face.key());interpreted[loop].append(face.key());
            markerVertices.insert(l._vertexLoops.value(loop));
        }
    }
    // A successful use must not certify a failed second owning occurrence.
    QSet<QString> failedMarkers;
    for(auto face=l._af.cbegin();face!=l._af.cend();++face){
        auto bounds=face->innerFaceBoundUris;bounds.prepend(face->outerFaceBoundUri);
        for(const auto& bound:bounds){
            const auto loop=l._fb.value(bound).edgeLoopUri;
            auto owner=objects.find(face.key());
            if(l._vertexLoops.contains(loop)&&(!l._naturalBoundFaces.contains(face.key())
                ||owner==objects.end()||owner->second->shape.IsNull())){
                failedMarkers.insert(bound);failedMarkers.insert(loop);
            }
        }
    }
    for(const auto& id:failedMarkers)interpreted.remove(id);
    for(auto marker=interpreted.cbegin();marker!=interpreted.cend();++marker){
        auto& n=node(marker.key(),l._vertexLoops.contains(marker.key())?"VertexLoop":"FaceBound");
        n.properties["representation"]="interpreted-natural-boundary";
        n.properties["nativeBindingAvailable"]=false;
        n.properties["representedBy"]=QJsonArray::fromStringList(marker.value());
    }
    // Explicit singular source loops have a zero-dimensional point set. Only
    // the construction owns a degenerate wire; public bindings retain the source
    // vertex and check the singular boundary on each declaring face.
    QMap<QString,QString> singularVertices;
    QMap<QString,QStringList> singularOwners;
    QSet<QString> failedSingular;
    for(auto face=l._singularBoundFaces.cbegin();face!=l._singularBoundFaces.cend();++face)
        for(const auto& bound:face.value()){
            const auto loop=l._fb.value(bound).edgeLoopUri;
            singularVertices[bound]=l._vertexLoops.value(loop);
            singularVertices[loop]=l._vertexLoops.value(loop);
        }
    for(auto face=l._af.cbegin();face!=l._af.cend();++face){
        auto bounds=face->innerFaceBoundUris;bounds.prepend(face->outerFaceBoundUri);
        for(const auto& bound:bounds){
            const auto loop=l._fb.value(bound).edgeLoopUri;
            if(!singularVertices.contains(bound)&&!singularVertices.contains(loop))continue;
            // buildFaces certified the defining vertex on this particular face.
            // A later face may repair a different occurrence of the same vertex.
            const auto owner=objects.find(face.key());
            const bool ownerContainsVertex=owner!=objects.end()&&!owner->second->shape.IsNull()
                &&l._singularBoundFaces.value(face.key()).contains(bound);
            for(const auto& id:{bound,loop})if(singularVertices.contains(id)){
                if(ownerContainsVertex)singularOwners[id].append(face.key());
                else failedSingular.insert(id);
            }
        }
    }
    for(auto binding=singularVertices.cbegin();binding!=singularVertices.cend();++binding){
        if(failedSingular.contains(binding.key())||singularOwners.value(binding.key()).isEmpty()){
            absent(binding.key(),"Explicit singular source boundary has an unverified owning face or source vertex");
            continue;
        }
        topology(binding.key(),l._vertexHandles.value(binding.value()));
        const auto found=objects.find(binding.key());
        if(found!=objects.end()){
            found->second->properties["sourceTopologyKind"]=l._vertexLoops.contains(binding.key())?"VertexLoop":"FaceBound";
            found->second->properties["sourceTopologyRole"]="explicit-singular-boundary";
            found->second->properties["sourceVertex"]=binding.value();
            found->second->properties["nativeBindingAvailable"]=true;
            found->second->properties["representedBy"]=QJsonArray::fromStringList(singularOwners.value(binding.key()));
        }
    }
    for(auto i=l._vertexHandles.cbegin();i!=l._vertexHandles.cend();++i){
        if(markerVertices.contains(i.key())&&!members.Contains(resolved(i.value()))){
            topology(i.key(),i.value(),false);
            auto found=objects.find(i.key());
            if(found!=objects.end()){
                found->second->properties["sourceTopologyRole"]="natural-boundary-marker";
                found->second->properties["allPartsVerifiedInVisibleModel"]=false;
            }
        }else topology(i.key(),i.value());
    }
    for(auto i=l._edgeHandles.cbegin();i!=l._edgeHandles.cend();++i)topology(i.key(),i.value());
    for(auto i=l._wireHandles.cbegin();i!=l._wireHandles.cend();++i)topology(i.key(),i.value());
    for(auto i=l._fbHandles.cbegin();i!=l._fbHandles.cend();++i)topology(i.key(),i.value());
    for(auto i=l._oe.cbegin();i!=l._oe.cend();++i){auto edge=objects.find(i->edgeCurveUri);if(edge==objects.end()||edge->second->shape.IsNull()){absent(i.key(),"Referenced edge is unavailable");continue;}
        auto value=edge->second->shape;if(!l._ec.value(i->edgeCurveUri).orientation)value.Reverse();if(!i->orientation)value.Reverse();topology(i.key(),value);
    }
    for(auto i=l._pts.cbegin();i!=l._pts.cend();++i){auto& n=node(i.key(),"Point");n.point=gp_Pnt(i->at(0),i->at(1),i->at(2));n.properties["coordinates"]=QJsonArray{i->at(0),i->at(1),i->at(2)};}
    for(auto i=l._dirs.cbegin();i!=l._dirs.cend();++i)try{
        auto& n=node(i.key(),"Direction");
        n.direction=gp_Dir(i->at(0),i->at(1),i->at(2));
        n.properties["sourceDirection"]=QJsonArray{i->at(0),i->at(1),i->at(2)};
    }catch(const Standard_Failure&){objects.erase(i.key());absent(i.key(),"Invalid source direction");}
    for(auto i=l._ax2.cbegin();i!=l._ax2.cend();++i)try{auto a=i.value();auto& n=node(i.key(),"Placement");n.placement=gp_Ax2(gp_Pnt(a[0],a[1],a[2]),gp_Dir(a[3],a[4],a[5]),gp_Dir(a[6],a[7],a[8]));}catch(const Standard_Failure&){objects.erase(i.key());absent(i.key(),"Invalid source placement");}
    QSet<QString> curves;for(auto k:l._lines.keys())curves.insert(k);for(auto k:l._circles.keys())curves.insert(k);for(auto k:l._ellipses.keys())curves.insert(k);for(auto k:l._bsc.keys())curves.insert(k);for(auto k:l._trimmed.keys())curves.insert(k);
    for(auto k:curves)try{if(l._sweptCurveFailures.contains(k)){absent(k,l._sweptCurveFailures[k]);continue;}auto c=l.edgeCurveGeom(k);if(c.IsNull())absent(k,"No source curve");else node(k,"Curve").curve=c;}catch(const Standard_Failure&){absent(k,"Source curve construction failed");}
    QSet<QString> surfaces;for(auto k:l._planes.keys())surfaces.insert(k);for(auto k:l._cyls.keys())surfaces.insert(k);for(auto k:l._cones.keys())surfaces.insert(k);for(auto k:l._spheres.keys())surfaces.insert(k);for(auto k:l._tori.keys())surfaces.insert(k);for(auto k:l._bss.keys())surfaces.insert(k);
    surfaces.unite(l._declaredExtrusions);
    surfaces.unite(l._declaredRevolutions);
    surfaces.unite(l._declaredOffsets);
    for(auto k:surfaces)try{auto s=l.faceSurfaceGeom(k);if(s.IsNull())absent(k,"No source surface");else {
        auto& n=node(k,"Surface");n.surface=s;
        if(l._declaredDegenerateTori.contains(k)){
            n.properties["selectOuter"]=l._torusSelectOuter.value(k);
            n.properties["sourceDifferentialNormalReversed"]=!l._torusSelectOuter.value(k);
        }
    }}catch(const Standard_Failure&){absent(k,"Source surface construction failed");}
    catch(const std::exception& e){absent(k,QString::fromUtf8(e.what()));}
    // Material roles come from explicit source declarations, never from spatial
    // nesting of unrelated inspection shells or an inferred hasShell domain.
    const QString B="http://www.example.org/BrepPMIOnt/brep#";
    auto materialQuery=[&](const QString& variables,const QString& pattern){
        auto rows=source.query("SELECT "+variables+" WHERE { GRAPH <"+l._graphUri+"> { "+pattern+" } }");
        if(!source.lastQueryError().isEmpty())throw std::runtime_error(("GeometryQueryFailed: "+source.lastQueryError()).toStdString());
        return rows;
    };
    bool legacyJt=false;
    for(auto row:materialQuery("?format","<"+l._graphUri+"> <"+B+"sourceFormat> ?format"))
        if(row["format"].compare("JT",Qt::CaseInsensitive)==0)legacyJt=true;
    struct Declaration { QSet<QString> shells,outer,occurrences,complete,types; };
    QMap<QString,Declaration> declarations;
    // Read each defining triple once, avoiding a shell x cavity-occurrence join.
    const QString rdfType="http://www.w3.org/1999/02/22-rdf-syntax-ns#type";
    for(auto row:materialQuery("?solid ?relation ?target",
        "?solid a <"+B+"Solid> . OPTIONAL { ?solid ?relation ?target . VALUES ?relation { "
        "<"+B+"hasShell> <"+B+"hasOuterShell> <"+B+"hasVoidShellOccurrence> "
        "<"+B+"materialDefinitionComplete> <"+rdfType+"> } }")) {
        auto& d=declarations[row["solid"]];
        const auto relation=row["relation"],target=row["target"];
        if(relation==B+"hasShell")d.shells.insert(target);
        else if(relation==B+"hasOuterShell")d.outer.insert(target);
        else if(relation==B+"hasVoidShellOccurrence")d.occurrences.insert(target);
        else if(relation==B+"materialDefinitionComplete")d.complete.insert(target);
        else if(relation==rdfType)d.types.insert(target);
    }
    struct Occurrence { QSet<QString> elements,orientations,types; };
    QMap<QString,Occurrence> occurrences;
    for(auto row:materialQuery("?occurrence ?element ?orientation ?type",
        "?solid <"+B+"hasVoidShellOccurrence> ?occurrence . "
        "OPTIONAL { ?occurrence <"+B+"shellElement> ?element } "
        "OPTIONAL { ?occurrence <"+B+"orientation> ?orientation } "
        "OPTIONAL { ?occurrence a ?type }")) {
        auto& o=occurrences[row["occurrence"]];
        if(!row["element"].isEmpty())o.elements.insert(row["element"]);
        if(!row["orientation"].isEmpty())o.orientations.insert(row["orientation"]);
        if(!row["type"].isEmpty())o.types.insert(row["type"]);
    }
    auto fail=[](const char* why){throw std::runtime_error(std::string("IndeterminateGeometry: ")+why);};
    for(auto entry=declarations.cbegin();entry!=declarations.cend();++entry) {
        auto d=entry.value();auto& region=material.regions[entry.key()];
        // Legacy typed single-shell solids have an unambiguous role. A sheet
        // has no typed Solid declaration and never enters this compatibility path.
        if(!legacyJt&&!d.types.contains(B+"SurfaceModel")&&d.outer.isEmpty()&&d.shells.size()==1&&d.occurrences.isEmpty())d.outer=d.shells;
        QSet<QString> referenced=d.shells;referenced.unite(d.outer);
        for(const auto& id:d.occurrences)referenced.unite(occurrences.value(id).elements);
        for(const auto& shell:referenced) {
            for(const auto& id:l._shellsData.value(shell))region.faces.insert(id);
            for(const auto& id:l._openShellsData.value(shell))region.faces.insert(id);
        }
        try {
            if(d.types.contains(B+"SurfaceModel"))fail("surface model is not a certified source material owner");
            if(d.outer.size()!=1)fail("source exterior shell is missing or ambiguous");
            for(const auto& complete:d.complete)if(complete!="true"&&complete!="1")fail("source material definition is incomplete");
            QSet<QString> expected=d.outer;std::vector<std::pair<QString,bool>> cavities;
            for(const auto& id:d.occurrences) {
                auto o=occurrences.value(id);
                if(o.elements.size()!=1||o.orientations.size()!=1||!o.types.contains(B+"ShellOccurrence"))fail("cavity occurrence is missing or malformed");
                const auto orientation=*o.orientations.cbegin();
                if(orientation!="true"&&orientation!="false"&&orientation!="1"&&orientation!="0")fail("cavity orientation is not Boolean");
                const auto shell=*o.elements.cbegin();
                if(expected.contains(shell))fail("material shell is repeated in incompatible roles");
                expected.insert(shell);cavities.emplace_back(shell,orientation=="true"||orientation=="1");
            }
            if(expected!=d.shells)fail("material shell membership disagrees with declared roles");
            auto shellShape=[&](const QString& id){
                if(!l._shellsData.contains(id)||l._shellsData.value(id).isEmpty()||l._buildFailures.contains(id))fail("material shell source members are unavailable");
                auto shell=l._registry.value(id);
                if(shell.IsNull()||shell.ShapeType()!=TopAbs_SHELL)fail("material shell was not reconstructed");
                // buildShells records missing declared faces on the shell itself.
                // Source operands do not have to occur verbatim in its repaired body.
                return TopoDS::Shell(shell);
            };
            auto exterior=shellShape(*d.outer.cbegin());std::vector<TopoDS_Shell> holes;
            for(const auto& cavity:cavities){auto shell=shellShape(cavity.first);if(!cavity.second)shell.Reverse();holes.push_back(shell);}
            region.solid=assembleMaterial(exterior,holes);
            topology(entry.key(),region.solid,false);
            auto bound=objects.find(entry.key());if(bound!=objects.end())bound->second->properties["sourceOwnedSolidAssemblyVerified"]=true;
        }catch(const Standard_Failure& error){region.failure=QString::fromUtf8(error.GetMessageString());absent(entry.key(),region.failure);}
        catch(const std::exception& error){region.failure=QString::fromUtf8(error.what());absent(entry.key(),region.failure);}
    }
    QSet<QString> available;
    for(const auto& entry:objects)if(!interpreted.contains(entry.first))available.insert(entry.first);
    for(auto failure=l._buildFailures.cbegin();failure!=l._buildFailures.cend();++failure)
        if(!available.contains(failure.key()))absent(failure.key(),failure.value());
    sourceCoverage=l._sourceCoverage.assess(available,unavailable,interpreted);
    for(auto& entry:objects){
        enableParallelFaceCache(*entry.second);
        // Frozen here for every face; only calls with BrepOperand::reuseIntermediates (B1-B3) read it.
        auto& slot=entry.second->interiorSampleCache;
        slot.value.reset();slot.frozenShape.Nullify();
        if(!entry.second->shape.IsNull()&&entry.second->shape.ShapeType()==TopAbs_FACE)slot.frozenShape=entry.second->shape;
    }
}
