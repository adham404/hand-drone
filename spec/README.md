# Spec

| File | What |
|---|---|
| [control-mapping.md](control-mapping.md) | How hand motion becomes drone commands |
| [reference/control_mapping.mjs](reference/control_mapping.mjs) | Reference implementation (source of truth) |
| [fixtures/control-mapping.json](fixtures/control-mapping.json) | Test vectors every port must reproduce |
| [protocol.md](protocol.md) | Band ↔ link ↔ flight controller ↔ simulator packets and MAVLink use |
| [budgets.md](budgets.md) | Mass, thrust, power, latency, range |

```bash
node spec/tools/gen-fixtures.mjs          # regenerate fixtures (checks behaviour first)
node spec/tools/check-fixtures.mjs [port] # replay fixtures through an implementation
```
