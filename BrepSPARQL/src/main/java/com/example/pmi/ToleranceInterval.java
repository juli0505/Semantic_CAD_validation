package com.example.pmi;

import java.util.regex.Pattern;

/** Literal value of pmi:tolerance (Definition 3). The owning quantity supplies the unit. */
public record ToleranceInterval(double upper, double lower, double nominal) {
    public static final String DATATYPE = "http://www.example.org/BrepPMIOnt/pmi#tolerance";
    private static final Pattern LEXICAL = Pattern.compile("\\(([^,()]*),([^,()]*),([^,()]*)\\)");
    /** Finite xsd:double lexical forms; INF and NaN are outside the lexical space of pmi:tolerance. */
    private static final Pattern DOUBLE = Pattern.compile("[+-]?(\\d+(\\.\\d*)?|\\.\\d+)([eE][+-]?\\d+)?");

    public ToleranceInterval {
        if (!Double.isFinite(upper) || !Double.isFinite(lower) || !Double.isFinite(nominal)
                || lower > nominal || nominal > upper)
            throw new IllegalArgumentException("Unrepresentable pmi:tolerance interval");
    }

    /** Lexical-to-value mapping: "(u,l,n)" with finite xsd:double components and l <= n <= u. */
    public static ToleranceInterval parse(String lexical) {
        var match = LEXICAL.matcher(lexical);
        if (!match.matches()) throw new IllegalArgumentException("Invalid pmi:tolerance lexical form: " + lexical);
        return new ToleranceInterval(component(match.group(1)), component(match.group(2)), component(match.group(3)));
    }

    private static double component(String text) {
        if (!DOUBLE.matcher(text).matches())
            throw new IllegalArgumentException("Invalid pmi:tolerance component: " + text);
        return Double.parseDouble(text);
    }

    public String lexical() {
        return "(" + number(upper) + "," + number(lower) + "," + number(nominal) + ")";
    }

    private static String number(double value) {
        if (value == 0) return "0";
        String s = Double.toString(value);
        return s.endsWith(".0") ? s.substring(0, s.length() - 2) : s;
    }
}
