# Checks

Each directory has three files. The engine executes `feature.ttl` in rule order, checks `validation.ttl` on the enriched repository, and exports that repository to `features.trig`. Run `query.rq` on this export to inspect violations. The SELECT alone does not detect features.

| Check | What the rules measure | Limits |
|---|---|---|
| [UC1](UC1) | A plastic solid from 5 through 200 g needs a marking. The rules use a density of 1.1 g/cm³, a depth limit of 5 mm and at least eight qualifying contours. | Contours do not establish the text or meaning of a marking. A hole can resemble a character. |
| [UC2](UC2) | For walls in a thickness transition, check a minimum thickness of 0.7 mm and a minimum change of 0.2 mm using the returned intervals. | The selection limits transitions to 20. A shoulder can resemble a transition. Isolated thin walls are outside this check. Unbound measurements are skipped. |
| [UC3](UC3) | Tube stability. The upper height bound must be less than three times the nominal outer diameter of the upper segment. | The detection query limits the selection to ten tubes. Missing dimensions can produce a warning. |

The numbering follows the paper. If you have results from the earlier order (tubes, markings, transitions), reuse the imported model graph and rerun validation to regenerate the feature IRIs and reports.

For UC1, declare the material in the default graph. If the part is known to be plastic and the graph has no material class, use the explicit flag.

```bash
Infrastructure/run.sh validate UC1 out/part.trig out/uc1 --plastic
Infrastructure/run.sh validate UC2 out/part.trig out/uc2
Infrastructure/run.sh validate UC3 out/part.trig out/uc3
```

The checks describe design rules for these examples. They do not certify manufacturing quality. Feature counts can depend on how the exporter splits surfaces and edges. A selection limit without a total ordering does not guarantee a repeatable subset.
