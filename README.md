# EE480-Adaptive-Control-Project
Code used in our EE480 Advanced Control (PBL) project at Maynooth University: Self-Tuning Adaptive Speed Control of an Autonomous Delivery Truck under Varying Payload.

This is a modular test bench. You can change the truck masses very quickly by editing the trucks list at the top of each script.

A delivery truck's mass changes a lot between empty (1000 kg) and fully loaded (8000 kg). A PI speed controller with fixed gains only works as intended at the mass it was tuned for. This project uses Recursive Least Squares (RLS) to estimate the truck's mass and resistance while it drives, then updates the PI gains to suit.
