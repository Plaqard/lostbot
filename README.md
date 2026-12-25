# lostbot

A simulated robot wakes up in a known floor plan without knowing where it is, and finds itself with a particle filter (Monte Carlo localization). It is a Rust library, a command-line tool and a small WebAssembly demo, with no third-party crates.

## Example

```
$ cargo run --release -- --kidnap-at 60
seed 1, 5000 particles, 24 beams

 step    time    error   heading   spread  state
    0    0.0s    0.94m  19.0 deg    0.38m  searching
   10    1.7s    6.76m 151.7 deg    0.31m  searching
      converged at step 15, 0.16 m from the truth
   20    3.3s    0.07m   1.8 deg    0.12m  converged
   30    5.0s    0.01m   3.3 deg    0.12m  converged
   40    6.7s    0.05m   1.1 deg    0.13m  converged
   50    8.3s    0.02m   0.5 deg    0.12m  converged
   60   10.0s    0.01m   2.4 deg    0.13m  converged
      kidnapped after step 60, moved 6.5 m
      lost confidence at step 61
      converged at step 67, 0.09 m from the truth
   70   11.7s    0.05m   4.6 deg    0.10m  converged
   80   13.3s    0.04m   0.7 deg    0.11m  converged
   90   15.0s    0.02m   1.8 deg    0.13m  converged
  100   16.7s    0.03m   0.1 deg    0.14m  converged
  110   18.3s    0.06m   1.2 deg    0.14m  converged
  120   20.0s    0.01m   1.6 deg    0.13m  converged
```

One step is one filter update, and there are 6 per simulated second. `error` and `heading` compare the estimate with the true pose, and `spread` is the size of the main cluster of particles. "Kidnapped" means the robot was moved without telling the filter.

Over 100 seeds, with each robot kidnapped halfway:

```
$ cargo run --release -- --trials 100
100 seeds from 1, 5000 particles; 10.0 s lost, then 10.0 s after kidnapping
global localization  100/100 (100.0%), median 1.7 s, 90% within 2.8 s, median final error 0.036 m
kidnap recovery      100/100 (100.0%), median 2.2 s, 90% within 3.3 s, median final error 0.040 m
```

A robot counts as located while the filter reports convergence and the estimate is within 0.3 m and 20 degrees of the truth. The times are simulated seconds.

## Run it

```
cargo run --release -- --steps 60 --map
cargo run --release -- --particles 500 --scan-noise 0.2 --trials 50
cargo run --release -- --help
cargo test
```

| Option | Meaning | Default |
| --- | --- | --- |
| `--seed N` | Random seed | 1 |
| `--particles N` | Number of particles | 5000 |
| `--steps N` | Filter updates to run | 120 |
| `--beams N` | Range beams per scan | 24 |
| `--scan-noise M` | Range noise, standard deviation in metres | 0.05 |
| `--odom-noise X` | Odometry noise multiplier | 1 |
| `--kidnap-at STEP` | Teleport the robot after this step | off |
| `--every N` | Print a table row every N steps | 10 |
| `--map` | Also draw the map at every table row | off |
| `--trials N` | Run N seeds, kidnap each robot halfway (or at `--kidnap-at`) and print success rates | off |

In the `--map` drawing, an arrow is the true robot, `◎` is the estimate and `·∘●` are particles, from few to many.

### Web demo

Build the module and copy it next to the page:

```
cargo build --release --lib --target wasm32-unknown-unknown && cp target/wasm32-unknown-unknown/release/lostbot.wasm web/
```

Then serve the folder, for example with `python3 -m http.server -d web`, and open http://localhost:8000. If your system asks for reduced motion, the demo starts paused.

- **Click the floor** to kidnap the robot to that spot.
- **Kidnap** moves it to a random spot.
- **Start lost** throws away everything the filter believes.

What you see:

- **Cyan dots:** the particles. They turn white where many overlap.
- **White-rimmed disc:** the true robot. The filter never sees this pose.
- **Orange arcs:** the filter's estimate. They wander while it searches and close up when it converges.
- **Orange glow on the walls:** new range readings, including the bad ones.

The dots glide to their new places instead of jumping, and the pool of light around the robot shows everything in view, not just the 24 beams. Both are only for looks.

## How it works

Each particle is one guess at the robot's position and heading. At first they are spread over the whole floor.

1. **Move.** Every particle moves by the measured wheel odometry, plus some random noise of its own.
2. **Weigh.** The range scan is placed on the map from each particle's pose. The closer its end points land to walls, the more weight the particle gets. Distances to walls are computed once, up front.
3. **Resample.** When too few particles hold most of the weight, the set is redrawn: heavy particles are copied and light ones dropped.
4. **Inject.** If scans suddenly fit worse than they usually do, up to 10% of the particles are replaced by random ones. This is how the filter recovers from a kidnapping.
5. **Estimate.** The answer is the average of the heaviest cluster. A plain average could land between two guesses, inside a wall.

The method follows augmented MCL from *Probabilistic Robotics* (Thrun, Burgard and Fox). The simulated scanner reaches 6 m, and 3% of its readings are random garbage.

The tests check that the robot is found and recovered in at least 90% of 20 seeds, and that it is not found when every reading is garbage. They also check the raycasts and distance field against slower methods, and that the robot never touches a wall.

## Limits

- This is a simulation only. There is no ROS interface and no real sensor data.
- There is one built-in 12 m by 8 m floor plan, and no option to load another.
- The robot drives itself using its true pose, so a bad estimate never affects where it goes. Only localization is being tested.
- "Converged" means the filter is confident, not that it is right.
- The map is static and exact. Nothing moves except the robot.
- The particle count is fixed. It does not shrink once the robot is found.

## License

MIT. See [LICENSE](LICENSE).

Built with Claude Code.
