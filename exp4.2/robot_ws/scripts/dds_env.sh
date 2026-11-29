#!/usr/bin/env bash
# Source AFTER machine-specific settings in every environment entry point.
# auto.sh reloads .lab_network.env even when called through run_cpu.sh.
# Override old inline XML there too; keep domain ID and localhost isolation.
# Leave enough participant indices for simulation, control and navigation.
export CYCLONEDDS_URI='<CycloneDDS>
  <Domain Id="any">
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>99</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>'
