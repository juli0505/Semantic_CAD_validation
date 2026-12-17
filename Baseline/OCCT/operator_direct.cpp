#include "backend/BrepOperations.h"
#include <STEPControl_Reader.hxx>
#include <StepData_StepModel.hxx>
#include <StepShape_Face.hxx>
#include <StepShape_EdgeCurve.hxx>
#include <StepShape_VertexPoint.hxx>
#include <StepShape_ClosedShell.hxx>
#include <StepShape_OpenShell.hxx>
#include <StepShape_ManifoldSolidBrep.hxx>
#include <TransferBRep.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>
#include <TopExp_Explorer.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepGProp.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <Standard_Version.hxx>
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <algorithm>
#include <random>
#include <set>
#include <iostream>
#include <cmath>
#include <fstream>
#include <sstream>

// Independent singleton direction roles: a planar face denotes its normal,
// a straight edge denotes its tangent. Mixed roles measure line-to-plane angle.
static std::optional<std::pair<gp_Dir,bool>> analyticDirection(const TopoDS_Shape& shape){
 if(shape.IsNull())return std::nullopt;
 if(shape.ShapeType()==TopAbs_FACE){BRepAdaptor_Surface s(TopoDS::Face(shape));if(s.GetType()==GeomAbs_Plane)return std::make_pair(s.Plane().Axis().Direction(),true);}
 if(shape.ShapeType()==TopAbs_EDGE){BRepAdaptor_Curve c(TopoDS::Edge(shape));if(c.GetType()==GeomAbs_Line)return std::make_pair(c.Line().Direction(),false);}
 return std::nullopt;
}
static std::optional<double> independentAngle(const TopoDS_Shape& a,const TopoDS_Shape& b){
 auto x=analyticDirection(a),y=analyticDirection(b);if(!x||!y)return std::nullopt;
 double cross=gp_Vec(x->first).Crossed(gp_Vec(y->first)).Magnitude(),dot=std::abs(x->first.Dot(y->first));
 return x->second==y->second?std::atan2(cross,dot):std::atan2(dot,cross);
}
static bool independentOrthogonal(double angle){return angle>=std::acos(-1.0)/2-Precision::Angular();}
static int angleControls(){
 auto line=[](gp_Dir d){return BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(d.X(),d.Y(),d.Z())).Shape();};
 auto plane=[](gp_Dir n){return BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0,0,0),n),-1,1,-1,1).Shape();};
 auto x=line(gp_Dir(1,0,0)),y=line(gp_Dir(0,1,0)),minusX=line(gp_Dir(-1,0,0)),xy=plane(gp_Dir(0,0,1)),yz=plane(gp_Dir(1,0,0)),tilt=line(gp_Dir(1,0,1));
 int checks=0;auto check=[&](const TopoDS_Shape& a,const TopoDS_Shape& b,double expected,bool orthogonal){for(auto pair:{std::make_pair(a,b),std::make_pair(b,a)}){auto actual=independentAngle(pair.first,pair.second);if(!actual||std::abs(*actual-expected)>1e-14||independentOrthogonal(*actual)!=orthogonal)throw std::runtime_error("Independent angle control failed");++checks;}};
 const double pi=std::acos(-1.0);check(x,minusX,0,false);check(x,y,pi/2,true);check(xy,xy,0,false);check(xy,yz,pi/2,true);check(x,xy,0,false);check(x,yz,pi/2,true);check(tilt,xy,pi/4,false);
 std::cout<<checks<<" analytic angle and orthogonal controls passed\n";return 0;
}
struct Entry { int id; QString kind,reason; GeometryObject object; int occurrences=0; };
int main(int argc,char**argv){
 if(argc==2&&std::string(argv[1])=="--self-test"){try{return angleControls();}catch(const std::exception& ex){std::cerr<<ex.what()<<"\n";return 1;}}
 if(argc<3){std::cerr<<"usage: operator_direct MODEL.step OUT.jsonl [seed]\n";return 2;}
 try {
 const unsigned seed=argc>3?std::stoul(argv[3]):1; std::mt19937 rng(seed);
 STEPControl_Reader reader;
 if(reader.ReadFile(argv[1])!=IFSelect_RetDone)throw std::runtime_error("STEP read failed");
 reader.SetSystemLengthUnit(1.0);
 if(!reader.TransferRoots())throw std::runtime_error("No transferred roots");
 TopoDS_Shape root=reader.OneShape();auto model=reader.StepModel();auto process=reader.WS()->TransferReader()->TransientProcess();
 TopTools_IndexedMapOfShape contextualShapes;std::map<int,std::set<int>> contextualOrientations;std::map<int,int> contextualCounts;
 for(auto type:{TopAbs_FACE,TopAbs_EDGE,TopAbs_VERTEX,TopAbs_SHELL,TopAbs_SOLID})
  for(TopExp_Explorer ex(root,type);ex.More();ex.Next()){int index=contextualShapes.Add(ex.Current());contextualOrientations[index].insert(ex.Current().Orientation());++contextualCounts[index];}
 std::map<int,Entry> entries;std::map<QString,std::vector<int>> groups;QJsonArray mappings;
 for(int i=1;i<=model->NbEntities();++i){auto entity=model->Value(i);QString kind;
  if(entity->IsKind(STANDARD_TYPE(StepShape_Face)))kind="face";
  else if(entity->IsKind(STANDARD_TYPE(StepShape_EdgeCurve)))kind="edge";
  else if(entity->IsKind(STANDARD_TYPE(StepShape_VertexPoint)))kind="vertex";
  else if(entity->IsKind(STANDARD_TYPE(StepShape_ClosedShell))||entity->IsKind(STANDARD_TYPE(StepShape_OpenShell)))kind="shell";
  else if(entity->IsKind(STANDARD_TYPE(StepShape_ManifoldSolidBrep)))kind="solid";else continue;
  int id=model->IdentLabel(entity);Entry e;e.id=id;e.kind=kind;e.object.id=QString::number(id);e.object.kind=kind;
  auto shape=TransferBRep::ShapeResult(process,entity);
  if(shape.IsNull())e.reason="No OCCT transfer mapping";
  else {
   TopoDS_Shape contextual;std::set<int> orientations;int index=contextualShapes.FindIndex(shape);
   if(index){contextual=contextualShapes(index);orientations=contextualOrientations[index];e.occurrences=contextualCounts[index];}
   if(e.occurrences==0)e.reason="Transfer shape absent from contextual root";
   else if((kind=="face"||kind=="shell"||kind=="solid")&&orientations.size()!=1)e.reason="Ambiguous contextual orientation";
   else {e.object.shape=(kind=="edge"||kind=="vertex")?shape:contextual;
    if(kind=="face"&&e.object.shape.Orientation()!=TopAbs_FORWARD&&e.object.shape.Orientation()!=TopAbs_REVERSED)e.reason="Unsupported contextual face orientation";
   }
  }
  QJsonObject m{{"id",QString("#%1").arg(id)},{"kind",kind},{"occurrences",e.occurrences},{"status",e.reason.isEmpty()?"available":"unavailable"}};
  if(!e.reason.isEmpty())m["reason"]=e.reason;
  if(!e.object.shape.IsNull())m["orientation"]=int(e.object.shape.Orientation());
  mappings.append(m);entries.emplace(id,std::move(e));groups[kind].push_back(id);
 }
 if(argc==5 && std::string(argv[4])=="--inventory"){
  QJsonObject pools;
  for(const auto& group:groups){
   QJsonArray ids;
   for(int id:group.second)ids.append(id);
   pools.insert(group.first,ids);
  }
  // Source faces incident on the same actual edge, with seams counted once.
  std::map<int,std::set<int>> incident;
  for(int id:groups["face"]){
   const auto& face=entries.at(id).object.shape;
   if(face.IsNull())continue;
   for(TopExp_Explorer ex(face,TopAbs_EDGE);ex.More();ex.Next())
    incident[contextualShapes.FindIndex(ex.Current())].insert(id);
  }
  QJsonArray neighbors,splines,axisCarriers;
  for(const auto& pair:entries){
   const auto& e=pair.second;
   if(e.object.shape.IsNull())continue;
   try{
    if(e.kind=="face"){
     const auto type=BRepAdaptor_Surface(TopoDS::Face(e.object.shape)).GetType();
     if(type==GeomAbs_BSplineSurface)splines.append(e.id);
     if(type==GeomAbs_Cylinder||type==GeomAbs_Cone||type==GeomAbs_Torus)axisCarriers.append(e.id);
    }else if(e.kind=="edge"){
     const auto edge=TopoDS::Edge(e.object.shape);
     if(BRep_Tool::Degenerated(edge))continue;
     const auto type=BRepAdaptor_Curve(edge).GetType();
     if(type==GeomAbs_Circle||type==GeomAbs_Ellipse)axisCarriers.append(e.id);
    }
   }catch(const Standard_Failure&){/* Remains eligible in the ordinary source-ID strata. */}
  }
  for(const auto& edge:incident)
   if(edge.first && edge.second.size()==2)
    neighbors.append(QJsonArray{*edge.second.begin(),*edge.second.rbegin()});
  QFile inventory(argv[2]);
  if(!inventory.open(QIODevice::WriteOnly|QIODevice::Truncate))throw std::runtime_error("Cannot write inventory");
  const auto encoded=QJsonDocument(QJsonObject{{"groups",pools},{"neighbors",neighbors},
    {"spline",splines},{"axis",axisCarriers}}).toJson(QJsonDocument::Compact);
  if(inventory.write(encoded)!=encoded.size()||!inventory.flush())throw std::runtime_error("Incomplete inventory");
  return 0;
 }
 QFile out(argv[2]);if(!out.open(QIODevice::WriteOnly|QIODevice::Truncate))throw std::runtime_error("Cannot open output");
 int counter=0;std::set<QString> seen;
 auto runCase=[&](QString op,std::vector<int> ids){
  QString key=op;QJsonArray ji,types;for(int id:ids){key+="/"+QString::number(id);ji.append(QString("#%1").arg(id));types.append(entries.at(id).kind);}if(!seen.insert(key).second)return;
  bool numeric=op=="area"||op=="volume"||op=="minDistance"||op=="minAngle";
  QString unit=op=="area"?"mm2":op=="volume"?"mm3":op=="minDistance"?"mm":op=="minAngle"?"rad":"1";
  bool independent=op=="area"||op=="volume"||op=="minDistance"||op=="intersects";
  QJsonObject row{{"caseId",QString("c%1").arg(++counter,6,10,QChar('0'))},{"op",op},{"ids",ji},{"operandKinds",types},{"kind",numeric?"numeric":"boolean"},{"unit",unit},{"oracle",independent?"independent":"shared"},{"oracleMethod",independent?(op=="area"||op=="volume"?"OCCT adaptive GProp epsilon 1e-10":"OCCT DistShapeShape"):"BrepOperations on direct STEP contextual shapes"},{"seed",double(seed)}};
  if(op=="withinZone")row["factor"]=1.0;
  try {
   std::vector<BrepOperand> args;for(int id:ids){auto& e=entries.at(id);if(!e.reason.isEmpty()){row["status"]="unavailable";row["reason"]=e.reason;break;}args.push_back({&e.object,&root});}
   if(!row.contains("status")){
    QJsonValue result;
    std::optional<double> angle;
    if(op=="minAngle"||op=="orthogonal")angle=independentAngle(args[0].object->shape,args[1].object->shape);
    if(angle){row["oracle"]="independent";row["oracleMethod"]="Analytic OCCT plane normals and straight-edge tangents; stable unoriented atan2 with mixed-role complement";result=op=="minAngle"?QJsonValue(*angle):QJsonValue(independentOrthogonal(*angle));}
    else if(op=="minDistance"||op=="intersects"){
     BRepExtrema_DistShapeShape d(args[0].object->shape,args[1].object->shape);if(!d.IsDone()||d.NbSolution()==0)throw std::runtime_error("OCCT distance solver failed");
     result=op=="intersects"?QJsonValue(d.Value()<=Precision::Confusion()):QJsonValue(d.Value());
    }else if(op=="area"||op=="volume"){
     auto shape=args[0].object->shape;GProp_GProps p;
     if(op=="area")BRepGProp::SurfaceProperties(shape,p,1e-10,false);
     else {if(shape.ShapeType()==TopAbs_SHELL){if(!BRep_Tool::IsClosed(shape))throw std::runtime_error("Open shell volume undefined");shape=BRepBuilderAPI_MakeSolid(TopoDS::Shell(shape)).Solid();}
      if(shape.ShapeType()!=TopAbs_SOLID||!BRepCheck_Analyzer(shape).IsValid())throw std::runtime_error("Invalid solid volume undefined");BRepGProp::VolumeProperties(shape,p,1e-10,true,false);}
     result=std::abs(p.Mass());
    }else {auto r=BrepOperations::evaluate(op,args,1.0);row["nativeResult"]=r;result=r.value("value");if(result.isUndefined()||result.isNull())throw std::runtime_error(QJsonDocument(r).toJson(QJsonDocument::Compact).constData());}
    if(result.isBool())row["status"]=result.toBool()?"true":"false";
    else if(result.isDouble()&&std::isfinite(result.toDouble())){row["status"]="value";row["value"]=result;}
    else throw std::runtime_error("Nonfinite or unsupported result");
   }
  }catch(const Standard_Failure& ex){row["status"]="error";row["reason"]=ex.GetMessageString();}
   catch(const std::exception& ex){row["status"]="error";row["reason"]=ex.what();}
  out.write(QJsonDocument(row).toJson(QJsonDocument::Compact)+"\n");out.flush();
 };
 if(argc==6 && std::string(argv[4])=="--plan"){
  std::ifstream plan(argv[5]);
  if(!plan)throw std::runtime_error("Cannot read plan");
  std::string line;
  while(std::getline(plan,line)){
   std::istringstream tokens(line);std::string op;std::vector<int> ids;int id;
   if(!(tokens>>op))throw std::runtime_error("Missing operator");
   while(tokens>>id)ids.push_back(id);
   if(!tokens.eof()||ids.empty())throw std::runtime_error("Invalid planned operands");
   runCase(QString::fromStdString(op),ids);
  }
 }else{
 // Source IDs are sampled before availability filtering: missing mappings remain visible.
 for(auto& g:groups){std::shuffle(g.second.begin(),g.second.end(),rng);size_t cap=g.first=="face"?8:g.first=="edge"?6:4;if(g.second.size()>cap)g.second.resize(cap);std::sort(g.second.begin(),g.second.end());}
 auto faces=groups["face"],edges=groups["edge"],vertices=groups["vertex"];
 for(auto kind:{"face","shell","solid"})for(int id:groups[kind]){runCase("area",{id});if(QString(kind)!="face")runCase("volume",{id});else{runCase("convex",{id});runCase("concave",{id});}}
 auto pairOps=[&](int a,int b){for(auto op:{"minDistance","minAngle","parallel","orthogonal","concentric","coplanar","intersects","in","tangent","convex","concave","connected","projOverlap","rotationalSupport"})runCase(op,{a,b});};
 for(size_t i=0;i<faces.size();++i){pairOps(faces[i],faces[i]);if(faces.size()>1){int b=faces[(i+1)%faces.size()];pairOps(faces[i],b);pairOps(b,faces[i]);}}
 // Add a bounded incident neighbor per selected face, preserving true topological adjacency.
 for(int a:faces){auto& sa=entries.at(a).object.shape;if(sa.IsNull())continue;bool found=false;
  for(auto& item:entries){auto& b=item.second;if(b.kind!="face"||b.id==a||b.object.shape.IsNull())continue;
   for(TopExp_Explorer x(sa,TopAbs_EDGE);x.More()&&!found;x.Next())for(TopExp_Explorer y(b.object.shape,TopAbs_EDGE);y.More();y.Next())if(x.Current().IsSame(y.Current())){found=true;break;}
   if(found){pairOps(a,b.id);pairOps(b.id,a);break;}
  }
 }
 for(size_t i=0;i<edges.size();++i){int a=edges[i],b=edges[(i+1)%edges.size()];for(auto op:{"minDistance","minAngle","parallel","orthogonal","concentric","coplanar","intersects","skew","in"})runCase(op,{a,b});if(!faces.empty()){runCase("asymptotic",{a,faces[i%faces.size()]});runCase("in",{a,faces[i%faces.size()]});}}
 for(size_t i=0;i<vertices.size();++i){int a=vertices[i],b=vertices[(i+1)%vertices.size()];runCase("withinZone",{a,b});runCase("minDistance",{a,b});for(auto kind:{"face","shell","solid"})if(!groups[kind].empty()){runCase("in",{a,groups[kind][0]});runCase("minDistance",{a,groups[kind][0]});}}
 // Explicit operation coverage even for topology-poor inputs; unsupported signatures remain errors.
 if(!entries.empty())for(auto op:{"minDistance","minAngle","parallel","orthogonal","concentric","coplanar","intersects","skew","in","tangent","convex","concave","connected","projOverlap","withinZone","asymptotic","rotationalSupport"})runCase(op,{entries.begin()->first,entries.begin()->first});
 }
 QFile meta(QString::fromUtf8(argv[2])+".metadata.json");if(!meta.open(QIODevice::WriteOnly))throw std::runtime_error("Cannot open metadata");
 QJsonObject validity;
 for(auto type:{TopAbs_FACE,TopAbs_EDGE,TopAbs_SHELL}){TopTools_IndexedMapOfShape shapes;TopExp::MapShapes(root,type,shapes);int valid=0,closed=0;
  for(int i=1;i<=shapes.Extent();++i){if(BRepCheck_Analyzer(shapes(i)).IsValid())++valid;if(type==TopAbs_SHELL&&BRep_Tool::IsClosed(shapes(i)))++closed;}
  QString name=type==TopAbs_FACE?"faces":type==TopAbs_EDGE?"edges":"shells";validity[name]=QJsonObject{{"total",shapes.Extent()},{"valid",valid},{"closed",closed}};
 }
 meta.write(QJsonDocument(QJsonObject{{"occtVersion",OCC_VERSION_COMPLETE},{"seed",double(seed)},{"caseCount",counter},{"lengthUnit","mm"},{"mapping",mappings},{"contextualValidity",validity},{"limitations","Only bounded source topology; shared production operators explicitly labeled; no universal correctness claim. Edge/vertex transfer orientation, unique contextual face/shell/solid orientation. Missing or ambiguous mappings retained."}}).toJson());
 std::cerr<<counter<<" cases written\n";return 0;
 }catch(const Standard_Failure& ex){std::cerr<<ex.GetMessageString()<<"\n";return 3;}catch(const std::exception& ex){std::cerr<<ex.what()<<"\n";return 3;}
}
