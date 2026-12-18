# MAVLink C library (vendored)

Source: https://github.com/mavlink/c_library_v2, commit 15be055e2cf48cc707555fc7bd16bfc676d2adff (2026-12-18).
Copied: the root headers and the `ardupilotmega` dialect with what it includes (`common`, `standard`, `minimal`,
`uAvionix`, `icarous`, `loweheiser`, `cubepilot`, `csAirLink`): ArduPilot reports EKF health in its own
`EKF_STATUS_REPORT`. Not modified.

Licence: the MAVLink project distributes its generated C libraries under the MIT licence (https://mavlink.io/en/,
"License"). The repository checkout carried no licence file; check the statement on mavlink.io before a release.
