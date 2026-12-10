# Place LabVIEW VIs here

Add the front-panel and block-diagram VIs for the DC-motor balancing
controller in this folder (e.g. `BalanceController.vi`). The LabVIEW VI
reads the DMP pitch angle streamed from the Arduino over VISA serial,
computes the PID control action, and sends motor commands back.
