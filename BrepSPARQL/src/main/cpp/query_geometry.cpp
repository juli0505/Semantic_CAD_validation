#include <jni.h>
#include "backend/BrepLoader.h"
#include "backend/BrepQuerySource.h"
#include "backend/GeometryHierarchy.h"
#include "backend/ShapeVerifier.h"
#include "backend/BrepOperations.h"
#include <BRepTools.hxx>
#include <QJsonDocument>
#include <QElapsedTimer>
#include <atomic>
#include <memory>
#include <stdexcept>

namespace {
std::atomic<long> live{0},created{0};
QString str(JNIEnv* env,jstring value){if(!value)return {};auto c=env->GetStringChars(value,nullptr);QString result=QString::fromUtf16(reinterpret_cast<const ushort*>(c),env->GetStringLength(value));env->ReleaseStringChars(value,c);return result;}
jstring text(JNIEnv* env,const QString& value){return env->NewString(reinterpret_cast<const jchar*>(value.utf16()),value.size());}
void error(JNIEnv* env,const char* message){if(!env->ExceptionCheck())env->ThrowNew(env->FindClass("java/lang/IllegalStateException"),message);}
class JavaSource final:public BrepQuerySource {
    JNIEnv* env;jobject data;jmethodID select;
public:
    JavaSource(JNIEnv* e,jobject d):env(e),data(d){select=env->GetMethodID(env->GetObjectClass(d),"select","(Ljava/lang/String;)Ljava/lang/String;");if(!select)throw std::runtime_error("Missing geometry dataset query API");}
    SparqlResult query(const QString& sparql) override{
        auto q=text(env,sparql);auto value=static_cast<jstring>(env->CallObjectMethod(data,select,q));env->DeleteLocalRef(q);
        if(env->ExceptionCheck())throw std::runtime_error("Geometry dataset callback failed");
        auto bytes=str(env,value).toUtf8();env->DeleteLocalRef(value);QJsonParseError parse;
        auto doc=QJsonDocument::fromJson(bytes,&parse);if(parse.error!=QJsonParseError::NoError||!doc.isArray())throw std::runtime_error("Invalid geometry query rows");
        SparqlResult result;for(auto value:doc.array()){SparqlRow row;auto object=value.toObject();for(auto i=object.begin();i!=object.end();++i)row[i.key()]=i.value().toString();result.append(row);}return result;
    }
};
struct Model {
    BrepLoader loader;TopoDS_Compound shape;GeometryHierarchy hierarchy;
    qint64 loadNs=0,indexNs=0;
};
Model& model(jlong pointer){if(!pointer)throw std::runtime_error("Closed geometry owner");return *reinterpret_cast<Model*>(pointer);}
}
extern "C" {
JNIEXPORT jlong JNICALL Java_com_example_occ_GeometryNative_create(JNIEnv* env,jclass,jobject data,jstring graph){
    try{auto m=std::make_unique<Model>();JavaSource source(env,data);QElapsedTimer clock;clock.start();m->loader.load(source,str(env,graph));m->shape=m->loader.compound();m->loadNs=clock.nsecsElapsed();clock.restart();m->hierarchy.index(m->loader,source,m->shape);m->indexNs=clock.nsecsElapsed();++live;++created;return reinterpret_cast<jlong>(m.release());}
    catch(const Standard_Failure& e){error(env,e.GetMessageString());}catch(const std::exception& e){error(env,e.what());}return 0;
}
JNIEXPORT jstring JNICALL Java_com_example_occ_GeometryNative_describe(JNIEnv* env,jclass,jlong pointer,jboolean hashes){
    try{auto& m=model(pointer);auto object=m.hierarchy.describe(hashes);object["nativeLoadNs"]=QString::number(m.loadNs);object["nativeIndexNs"]=QString::number(m.indexNs);return text(env,QString::fromUtf8(QJsonDocument(object).toJson(QJsonDocument::Compact)));}
    catch(const Standard_Failure& e){error(env,e.GetMessageString());}catch(const std::exception& e){error(env,e.what());}return nullptr;
}
JNIEXPORT jstring JNICALL Java_com_example_occ_GeometryNative_report(JNIEnv* env,jclass,jlong pointer){
    try{auto& m=model(pointer);auto report=ShapeVerifier::verify(m.shape,m.loader.faceRegistry(),{}).toJson();
        const auto& coverage=m.hierarchy.sourceCoverage;
        report["sourceCoverage"]=QJsonObject{{"profile",coverage.value("profile")},{"scope",coverage.value("scope")},
            {"state",coverage.value("state")},{"entityCount",coverage.value("entityCount")},
            {"requiredMissingBindings",coverage.value("requiredMissingBindings")},
            {"unusedMissingBindings",coverage.value("unusedMissingBindings")},
            {"incompleteRootCount",coverage.value("incompleteRoots").toArray().size()},
            {"issueCount",coverage.value("issues").toArray().size()}};
        if(coverage.contains("requiredMissingRepresentations")){
            auto summary=report["sourceCoverage"].toObject();
            summary["requiredMissingRepresentations"]=coverage.value("requiredMissingRepresentations");
            summary["interpretedBoundaryCount"]=coverage.value("interpretedBoundaryCount");
            report["sourceCoverage"]=summary;
        }
        return text(env,QString::fromUtf8(QJsonDocument(report).toJson(QJsonDocument::Compact)));}
    catch(const Standard_Failure& e){error(env,e.GetMessageString());}catch(const std::exception& e){error(env,e.what());}return nullptr;
}
JNIEXPORT void JNICALL Java_com_example_occ_GeometryNative_writeModel(JNIEnv* env,jclass,jlong pointer,jstring path){try{BRepTools::Write(model(pointer).shape,str(env,path).toUtf8().constData());}catch(const Standard_Failure& e){error(env,e.GetMessageString());}catch(const std::exception& e){error(env,e.what());}}
JNIEXPORT void JNICALL Java_com_example_occ_GeometryNative_destroy(JNIEnv*,jclass,jlong pointer){if(pointer){delete reinterpret_cast<Model*>(pointer);--live;}}
static jstring evaluate(JNIEnv* env,jstring operation,jlongArray owners,jobjectArray ids,jdouble factor,bool collectFacts,bool reuseIntermediates=false){
    try{
        const auto count=env->GetArrayLength(owners);
        if(count!=env->GetArrayLength(ids))throw std::runtime_error("TypeError: mismatched operation arguments");
        std::vector<jlong> handles(count);env->GetLongArrayRegion(owners,0,count,handles.data());
        std::vector<BrepOperand> operands;operands.reserve(count);
        for(jsize i=0;i<count;i++){
            auto& owner=model(handles[i]);auto id=static_cast<jstring>(env->GetObjectArrayElement(ids,i));
            const auto key=str(env,id);env->DeleteLocalRef(id);auto found=owner.hierarchy.objects.find(key);
            if(found==owner.hierarchy.objects.end())throw std::runtime_error("UnavailableEntity: object is absent from the native owner");
            operands.push_back(BrepOperand::fromSource(*found->second,owner.shape,owner.hierarchy.material,owner.hierarchy.boundaries));
            operands.back().reuseIntermediates=reuseIntermediates;
        }
        auto result=BrepOperations::evaluate(str(env,operation),operands,factor,collectFacts);
        return text(env,QString::fromUtf8(QJsonDocument(result).toJson(QJsonDocument::Compact)));
    }catch(const Standard_Failure& e){error(env,e.GetMessageString());}
    catch(const std::exception& e){error(env,e.what());}return nullptr;
}
JNIEXPORT jstring JNICALL Java_com_example_occ_GeometryNative_evaluate(JNIEnv* env,jclass,jstring operation,jlongArray owners,jobjectArray ids,jdouble factor){
    return evaluate(env,operation,owners,ids,factor,false);
}
JNIEXPORT jstring JNICALL Java_com_example_occ_GeometryNative_evaluateWithFacts(JNIEnv* env,jclass,jstring operation,jlongArray owners,jobjectArray ids,jdouble factor){
    return evaluate(env,operation,owners,ids,factor,true);
}
// Paper configurations B1-B3: the reasoner selects fact collection (B2/B3) and reuse of
// intermediate results (B1-B3). B0, OFF and the ON modes keep the two entry points above.
JNIEXPORT jstring JNICALL Java_com_example_occ_GeometryNative_evaluateWithOptions(JNIEnv* env,jclass,jstring operation,jlongArray owners,jobjectArray ids,jdouble factor,jboolean collectFacts,jboolean reuseIntermediates){
    return evaluate(env,operation,owners,ids,factor,collectFacts==JNI_TRUE,reuseIntermediates==JNI_TRUE);
}
JNIEXPORT jlong JNICALL Java_com_example_occ_GeometryNative_liveModels(JNIEnv*,jclass){return live.load();}
JNIEXPORT jlong JNICALL Java_com_example_occ_GeometryNative_createdModels(JNIEnv*,jclass){return created.load();}
JNIEXPORT jint JNICALL Java_com_example_occ_GeometryNative_version(JNIEnv*,jclass){return 4;}
}
