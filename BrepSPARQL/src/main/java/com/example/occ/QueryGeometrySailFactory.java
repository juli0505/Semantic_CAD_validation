package com.example.occ;
import org.eclipse.rdf4j.sail.Sail;
import org.eclipse.rdf4j.sail.config.*;
public final class QueryGeometrySailFactory implements SailFactory {
    public static final String TYPE="brep:QueryGeometrySail";
    @Override public String getSailType(){return TYPE;}
    @Override public SailImplConfig getConfig(){return new Config();}
    @Override public Sail getSail(SailImplConfig config){if(!TYPE.equals(config.getType()))throw new SailConfigException("Wrong geometry Sail type");return new QueryGeometrySail();}
    public static final class Config extends AbstractDelegatingSailImplConfig {public Config(){super(TYPE);}}
}
