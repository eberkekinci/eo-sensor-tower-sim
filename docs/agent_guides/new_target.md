# Agent guide: new target type

First check whether the generic primitive or aircraft adapter can express the
target. If a new type is needed, keep its geometry/animation adapter in
`eo_scenarios`; the Supervisor still owns deterministic simulation-time motion.
Do not add autonomous vehicle/flight control, target selection, or tracking
claims. Give each instance a unique ID/DEF, make path crossings and occlusion
explicit in configuration, and add focused validation. Audit every new asset's
source and redistribution terms before commit. Require a GUI checkpoint for
appearance, scale, orientation, motion, camera visibility, crossings, and
occlusion.
