package com.example.pipeline;

import java.util.ArrayList;
import java.util.List;
import java.util.regex.Pattern;

/** Shared lexical boundary for supported Part21 exchange structures and instance fragments. */
final class StepPart21 {
    private StepPart21() {}
    private static final Pattern DATA = Pattern.compile("DATA(?:\\s*\\(.*\\))?", Pattern.DOTALL);

    /**
     * Returns comment-free instance statements from exactly one DATA section.
     * Bare instance fragments are supported for internal dictionary diagnostics;
     * an exchange structure with missing/extra sections is never treated as a fragment.
     */
    static List<String> instances(String content) {
        List<String> statements = statements(content), out = new ArrayList<>();
        boolean fragment = !statements.isEmpty() && statements.stream().allMatch(s -> s.startsWith("#"));
        if (fragment) return statements;
        boolean inData = false;
        int sections = 0;
        for (String statement : statements) {
            if (DATA.matcher(statement).matches()) {
                if (inData || ++sections != 1)
                    throw new IllegalArgumentException("Multiple STEP DATA sections are not supported");
                inData = true;
            } else if (statement.equals("ENDSEC")) {
                inData = false;
            } else if (inData) {
                if (!statement.startsWith("#"))
                    throw new IllegalArgumentException("Unsupported statement inside STEP DATA: " + statement);
                out.add(statement);
            } else if (statement.startsWith("#")) {
                throw new IllegalArgumentException("STEP instance outside DATA section");
            }
        }
        if (sections != 1 || inData)
            throw new IllegalArgumentException("Expected one terminated STEP DATA section");
        return out;
    }

    private static List<String> statements(String content) {
        List<String> out = new ArrayList<>();
        StringBuilder current = new StringBuilder();
        boolean quoted = false, binary = false, comment = false;
        for (int i = 0; i < content.length(); i++) {
            char c = content.charAt(i);
            if (comment) {
                if (c == '*' && i+1 < content.length() && content.charAt(i+1) == '/') {
                    comment = false;
                    i++;
                }
                continue;
            }
            if (!quoted && !binary && c == '/' && i+1 < content.length() && content.charAt(i+1) == '*') {
                current.append(' ');
                comment = true;
                i++;
            } else if (!binary && c == '\'') {
                current.append(c);
                if (quoted && i+1 < content.length() && content.charAt(i+1) == '\'') {
                    current.append(content.charAt(++i));
                } else quoted = !quoted;
            } else if (!quoted && c == '"') {
                current.append(c);
                binary = !binary;
            } else if (!quoted && !binary && c == ';') {
                String statement = current.toString().trim();
                if (!statement.isEmpty()) out.add(statement);
                current.setLength(0);
            } else current.append(c);
        }
        if (quoted || binary || comment)
            throw new IllegalArgumentException("Unterminated STEP string, binary literal or comment");
        if (!current.toString().isBlank())
            throw new IllegalArgumentException("Unterminated STEP statement");
        return out;
    }
}
