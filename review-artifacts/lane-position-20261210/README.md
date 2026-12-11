# Lane-position trial candidate

The parent commit is the code-only installed-device backup before this trial. The candidate adds slow integral feedback inside the existing centering acceleration limit, using a guard-feasible integral setpoint. Existing proportional/heading response, clearance, lead, confidence, curve and maneuver gates are preserved. Stale-model preference uses the existing faster guard fade.

Validation before installation: 14 coordinator tests and 47 focused checks passed; 2,170 recorded geometry frames were compared; four synthetic feedback cases passed. Recorded geometry checks are per-frame comparisons, not a stateful neural-model or vehicle replay. Physical lane placement and faint-line assistance remain unvalidated.

The two analysis scripts are archival harnesses. They expect sibling current/ and candidate/ source captures; populate those from the parent backup and this branch to reproduce them. No drive recordings or private runtime configuration are included.
