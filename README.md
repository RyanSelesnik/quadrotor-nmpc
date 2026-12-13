# Two-Stage Nonlinear MPC for Quadrotor Obstacle Navigation

Interactive explorable project page showcasing a two-stage 3D RRT* + direct-transcription nonlinear MPC controller with offset-free disturbance estimation for 12-state quadrotor flight.

**Live page:** https://ryanselesnik.github.io/quadrotor-nmpc/

- `index.html` tells the story in scroll-driven 3D scenes (`story-*.js`, `scene3d.js`, `story.css`).
- `demos.html` has the interactive demos and full results (`app.js`, `sim_engine.js`).
- `scripts/course10/build.sh` regenerates `story-data.js` (needs Node, and Python with CasADi and NumPy).

To run it locally: `python3 -m http.server 8000`, then open http://localhost:8000.
