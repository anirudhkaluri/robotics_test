## Working Startup

Run `run_map_viewer.sh` only inside the Docker container.
Do not run it from your host shell.

## Terminal 1: Start Docker

From the `demo/` directory on your host:

```bash
docker compose up -d --build
```

## Terminal 2: Build The ROS Package

Open a new terminal, then enter the container:

```bash
docker compose exec map_viewer bash
```

Inside the container:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select map_viewer
source install/setup.bash
```

## Terminal 3: Run Everything

Open a new terminal, then enter the container:

```bash
docker compose exec map_viewer bash
```

Inside the container (default start at origin):

```bash
bash ./run_map_viewer.sh
```

Or with a custom robot starting position:

```bash
START_X=-3.0 START_Y=0.5 bash ./run_map_viewer.sh
```

Or with a custom world file:

```bash
WORLD_FILE=/workspace/my_custom.world bash ./run_map_viewer.sh
```

## Output

PNG images are saved to `demo/output/`:
- `map_base.png` — clean top-down map of the world
- `map_annotated.png` — map with robot marker + LLM description overlay
