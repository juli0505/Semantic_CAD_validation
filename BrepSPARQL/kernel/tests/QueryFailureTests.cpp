#include "backend/BrepLoader.h"
#include "backend/GeometryHierarchy.h"
#include <iostream>
#include <stdexcept>

struct FakeSource: BrepQuerySource {
    int calls=0,failAt=0;bool throws=false;QString last;
    SparqlResult query(const QString&) override{
        ++calls;last.clear();if(calls==failAt){if(throws)throw std::runtime_error("callback-failed");last="HTTP503 injected diagnostic";}return {};
    }
    QString lastQueryError()const override{return last;}
};
int main(){int checks=0,failures=0;auto check=[&](bool x,const char* msg){++checks;if(!x){++failures;std::cerr<<msg<<'\n';}};
    for(int at:{1,7})for(bool throws:{false,true}){
        FakeSource source;source.failAt=at;source.throws=throws;BrepLoader loader;bool rejected=false;
        try{loader.load(source,"http://example.org/fault#model");}catch(const std::exception& e){rejected=QString(e.what()).contains(throws?"callback-failed":"GeometryQueryFailed");}
        check(rejected,"Query failure must not become empty geometry rows");check(source.calls==at,"Stop at failed query");check(loader.builtFaceCount()==0,"No partial native face construction after query failure");
    }
    FakeSource source;BrepLoader loader;loader.load(source,"http://example.org/empty#model");check(loader.builtFaceCount()==0,"A successful empty SELECT remains empty data");
    GeometryHierarchy hierarchy;source.failAt=source.calls+1;bool rejected=false;
    try{hierarchy.index(loader,source,loader.compound());}catch(const std::exception& e){rejected=QString(e.what()).contains("GeometryQueryFailed");}
    check(rejected,"Final ownership query failure must also propagate");
    std::cout<<checks<<" checks, "<<failures<<" failures\n";return failures?1:0;
}
