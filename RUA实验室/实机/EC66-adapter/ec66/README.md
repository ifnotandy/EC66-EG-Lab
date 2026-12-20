# EC66 + EG observation backend

ORA CellAdapter for one arm. The replay config uses HDF5 via sim_cell_adapter; it is a recorded observation source, not a physics simulator. The explicit readonly config uses controller telemetry, EG status, the lab FT receiver and optional RealSense streams. See the station documentation under ~/Andy/RUA/ec66_adapter. This backend has no motion or emergency-stop implementation. No YAM calibration applies.
