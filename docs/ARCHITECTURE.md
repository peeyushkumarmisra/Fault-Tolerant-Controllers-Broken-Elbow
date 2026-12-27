# Architecture

I built an arena with ten identical robot arms in a circle, one for each controller. An arm has four joints: a base that turns, a shoulder, and an elbow that bends up and down and left and right. In every run one arm moves and the other nine stand still.

The live arm draws a figure 8 until I kill both elbow motors and the forearm hangs loose. The base and the shoulder then have to pull it back along the exact line it was lying on, the only space known to be empty. The score is how far the hand strays from that line.

I built the code around two ideas:

- The referee owns everything that must be the same for all ten: the target, the moment of the snap, the torque limit and the log. A controller gets angles and a target, and only answers with torque.
- Nothing important is written twice. I use the same C++ code for Gazebo and for a quick simulator without ROS, which reaches it through a small C bridge.

**Contents**

- [How a run works](#how-a-run-works)
- [Data flow](#data-flow): [ROS 2 topics](#ros-2-topics), [timing](#timing-of-one-control-step), [quick simulator](#quick-simulator-and-scores), [numbers and models](#one-set-of-numbers-one-arm)
- [Module map](#module-map): [folders](#folders), [C++](#c-files), [planners](#who-uses-which-planner), [Python](#python-files), [classes](#classes)
- [Call graph](#call-graph)
- [Tables](#tables): [topics](#topics), [rates](#rates), [latency budget](#latency-budget), [planners](#planners), [files and functions](#files-and-functions), [tests](#tests), [other files](#other-files)

The rates are the ones set in the config files. The scores and planning times come from the quick simulator.

As a cross-check, Python files, classes and imports were compared with pyreverse (pylint 4.2.1), and C++ files, classes, includes and calls with Doxygen 1.9.8 and Graphviz 2.43. These tools don't list dotted call arrows or Python calls, so those were checked against the source.

## How a run works

Only the pull back counts for the main score.

```mermaid
flowchart LR
    hold["Hold<br/>folded arm, until the<br/>controller answers<br/>(Gazebo only)"] --> reach["Reach<br/>3 s to the edge of<br/>the shared middle"]
    reach --> draw["Draw<br/>figure 8, 4 s per loop,<br/>all four motors work"]
    draw --> snap["Snap<br/>both elbow motors die at<br/>7.5 s (edge), 8.5 s (crossing)<br/>or 9.5 s (centre)"]
    snap --> plan["Plan<br/>the controller works out<br/>its way back, once"]
    plan --> pull["Pull back<br/>the hand slides 0.8 m along<br/>the old line of the forearm"]
    pull --> settle["Settle<br/>shoulder up, the loose<br/>forearm stops swinging"]
    settle --> save["Save<br/>log and scores,<br/>20 s after the snap"]
```

RL is the one controller that doesn't plan at the snap. Its network answers step by step.

Three more scenarios have no snap:

- `nominal`: just draw
- `heavy_load`: 0.75 kg extra at the hand, and the controller isn't told
- `disturbed`: outside pushes on the shoulder and the elbow

## Data flow

### ROS 2 topics

A controller never talks to the motors itself. Its torque goes to the referee, which cuts it to 100 N m and sets both elbow torques to zero after the snap.

```mermaid
flowchart TD
    gazebo["Gazebo<br/>physics, one step per ms"]
    broadcaster["joint_state_broadcaster<br/>ros2_control, inside Gazebo"]
    torque["torque<br/>forward_command_controller,<br/>inside Gazebo"]
    referee["referee_node<br/>target, snap, gate, log"]
    controller["controller<br/>controller_node (C++) or<br/>python_node.py (MPC, RL)"]
    trail["trail_node.py<br/>drawings, only with a window"]
    results[("results/<br/>timeseries.csv, meta.json")]

    gazebo -- "angles, speeds" --> broadcaster
    broadcaster -- "/joint_states" --> referee
    broadcaster -- "/joint_states" --> controller
    broadcaster -- "/joint_states" --> trail
    referee -- "/arm/reference<br/>/arm/elbow_failed" --> controller
    controller -- "/arm/torque_cmd<br/>/arm/compute_us" --> referee
    referee -- "/torque/commands" --> torque
    torque -- "effort" --> gazebo
    referee -- "/arm/elbow_failed" --> trail
    trail -- "/marker_array<br/>(Gazebo service)" --> gazebo
    referee -- "log, saved at the end" --> results
```

I left out `/clock` and `/arm/torque_applied`, which are in the topics table, and the standard `robot_state_publisher`, which runs with the live arm's model. The referee and the controller run on simulated time.

### Timing of one control step

This is the loop as I designed it.

```mermaid
sequenceDiagram
    participant G as Gazebo
    participant R as referee_node
    participant C as controller
    Note over G,C: Step n
    G->>R: /joint_states (n)
    G->>C: /joint_states (n)
    R->>C: /arm/elbow_failed, /arm/reference (n)
    R->>G: /torque/commands (answer to n-1)
    C->>C: works out the torque
    C->>R: /arm/torque_cmd (n)
    Note over G,C: Step n+1, 1 ms later
    G->>R: /joint_states (n+1)
    R->>G: /torque/commands (answer to n)
    Note over G,C: Step n+2, 2 ms after the measurement
    G->>G: that torque moves the arm
```

ROS 2 doesn't wait for a slow node. If an answer is late, the referee keeps sending the last torque it got. That happens for a few steps at the snap, while a controller plans (see the [latency budget](#latency-budget)).

### Quick simulator and scores

Both simulators write the same columns, and a test compares the two headers.

```mermaid
flowchart LR
    sim["QuickSim and fly<br/>arena/quick_sim.py<br/>keeps angles, speeds, time"]
    control["controller.command<br/>C++ through the bridge,<br/>or Mpc, or Rl"]
    wait["waiting line<br/>2 steps, 2 ms"]
    gate["apply_gate, report_push<br/>C++ through the bridge"]
    move["step_arm<br/>Pinocchio, 1 ms step"]
    gazebo["referee_node<br/>in a Gazebo run"]
    results[("results/<br/>timeseries.csv<br/>meta.json")]
    saved["check.py, scoreboard.py<br/>score saved runs"]
    direct["retrace.py, tune.py<br/>fly and score in one go"]

    sim -- "angles, speeds,<br/>time, elbow dead?" --> control
    control -- "torque asked" --> wait
    wait --> gate
    gate -- "torque felt" --> move
    move -- "new angles<br/>and speeds" --> sim
    sim -- "log" --> results
    sim -- "log" --> direct
    gazebo -- "log" --> results
    results --> saved
```

The waiting line copies the 2 ms delay that I designed the ROS loop to have.

### One set of numbers, one arm

Every number is in `params.yaml`, with one exception. `arena/motors.yaml` repeats the 1000 Hz, because ros2_control reads its own file. If you change one, change both.

```mermaid
flowchart LR
    params["params.yaml<br/>every number"]
    urdf["arena/arm.urdf.xacro<br/>the arm"]
    world["arena/arena.sdf.xacro<br/>the world"]
    paramscpp["Params<br/>C++ reader"]
    paramspy["load_params<br/>Python reader"]
    modelcpp["ArmModel<br/>C++, Pinocchio"]
    modelpy["Arm<br/>Python, Pinocchio"]
    gz["Gazebo"]
    trainpull["train_pull.py"]
    trainrl["train_rl.py"]
    pullnet["pull_net.yaml<br/>read by PullNet"]
    policy["policy.npz<br/>read by Rl"]

    params --> urdf
    params --> world
    params --> paramscpp
    params --> paramspy
    world --> gz
    urdf --> gz
    urdf --> modelcpp
    urdf --> modelpy
    paramspy --> trainpull
    paramspy --> trainrl
    modelpy --> trainpull
    trainpull --> pullnet
    trainpull -- "flat arm, practice snaps" --> trainrl
    trainrl --> policy
```

In the `heavy_load` scenario only the simulated arm gets the hidden weight. The controllers always load the normal arm.

## Module map

An arrow means "includes" (C++) or "imports" (Python). I left the tests out of the diagrams and listed them in a [table](#tests).

### Folders

Two arrows go both ways between folders, but no file includes or imports itself in a circle.

```mermaid
flowchart TD
    evaluation["evaluation<br/>scores, benchmark, tuning"]
    arena["arena<br/>figure 8, gate, referee,<br/>Gazebo files, quick simulator"]
    shared["controllers/shared<br/>arm equations, nodes, bridge"]
    mpc["controllers/mpc"]
    rl["controllers/rl"]
    subgraph cpp["Eight C++ controllers, in controllers/"]
        smc["smc"]
        pid["pid"]
        lqr["lqr"]
        h_infinity["h_infinity"]
        computed_torque["computed_torque"]
        adaptive["adaptive"]
        backstepping["backstepping"]
        nn_smc["nn_smc"]
    end

    evaluation --> arena
    evaluation --> shared
    arena <--> shared
    arena --> mpc
    arena --> rl
    mpc --> shared
    rl --> shared
    rl --> nn_smc
    cpp <--> shared
    lqr --> arena
    h_infinity --> arena
    h_infinity --> lqr
    adaptive --> computed_torque
    backstepping --> computed_torque
    nn_smc --> computed_torque
```

`arena` needs the arm equations from `shared`. `shared` needs the figure 8 and the gate for the bridge, and the quick simulator's `make_controller` for the Python node.

### C++ files

All eight C++ controllers implement the interface in `controller.hpp`. `controller.cpp` includes all eight, because `make_controller` builds one by name.

Each box is a `.hpp` and `.cpp` pair, except the two nodes (only `.cpp`) and `joint_reader` (only `.hpp`). I left out `types.hpp` and `params.hpp`, because almost every file uses them.

```mermaid
flowchart TD
    referee_node["arena/referee_node"]
    controller_node["shared/controller_node"]
    bridge["shared/bridge<br/>C functions for Python"]
    joint_reader["shared/joint_reader"]
    figure8["arena/figure8"]
    gate["arena/gate"]
    run_log["arena/run_log"]
    controller["shared/controller<br/>Controller, Pilot, make_controller"]
    eight["the eight C++ controllers<br/>see the next diagram"]
    rescue_path["shared/rescue_path"]
    arm_model["shared/arm_model"]

    referee_node --> joint_reader
    referee_node --> figure8
    referee_node --> gate
    referee_node --> run_log
    referee_node --> arm_model
    controller_node --> joint_reader
    controller_node --> controller
    bridge --> figure8
    bridge --> gate
    bridge --> run_log
    bridge --> controller
    controller <--> eight
    eight -- "only LQR and<br/>H-infinity" --> figure8
    controller --> rescue_path
    controller --> arm_model
```

### Who uses which planner

At the snap, a controller searches for a pull on what I call a flat arm: only the shoulder and the loose elbow, with the base standing still. It's hundreds of times faster than the full model.

```mermaid
flowchart LR
    subgraph controllers["Controllers"]
        smc["smc"]
        pid["pid"]
        lqr["lqr"]
        h_infinity["h_infinity"]
        computed_torque["computed_torque"]
        adaptive["adaptive"]
        backstepping["backstepping"]
        nn_smc["nn_smc"]
    end
    subgraph planners["Planners"]
        whip["smc/whip"]
        planned_moves["pid/planned_moves"]
        planned_pull["lqr/planned_pull"]
        planned_push["computed_torque/planned_push"]
        pull_net["nn_smc/pull_net<br/>trained network"]
    end
    figure8["arena/figure8"]
    riccati["shared/riccati"]
    flat_arm["shared/flat_arm"]
    arm_model["shared/arm_model"]

    smc --> whip
    pid --> planned_moves
    lqr --> planned_pull
    h_infinity --> planned_pull
    computed_torque --> planned_push
    adaptive --> planned_push
    backstepping --> planned_push
    nn_smc --> planned_push
    nn_smc --> pull_net
    pull_net --> planned_push
    whip --> flat_arm
    planned_moves --> flat_arm
    planned_pull --> flat_arm
    planned_push --> flat_arm
    flat_arm --> arm_model
    lqr --> riccati
    lqr --> figure8
    h_infinity --> riccati
    h_infinity --> figure8
```

MPC and RL are written in Python and don't use these planners. MPC has `planned_slide.py`, with its own flat arm formulas. RL has no planner, because its rescue network replaces the search.

RL practises on `flat_arm` from `controllers/nn_smc/train_pull.py`, the Python twin of `flat_arm.cpp`. The [planner table](#planners) has the details.

### Python files

These files run an arm:

```mermaid
flowchart TD
    demo_launch["arena/demo.launch.py"]
    trail_node["arena/trail_node.py"]
    python_node["shared/python_node.py"]
    places["arena/places.py"]
    trail["arena/trail.py"]
    quick_sim["arena/quick_sim.py"]
    mpc["mpc/mpc.py"]
    planned_slide["mpc/planned_slide.py"]
    rl["rl/rl.py"]
    senses["rl/senses.py"]
    train_pull["nn_smc/train_pull.py"]
    arm["shared/arm.py"]
    bridge["shared/bridge.py<br/>calls the C++ library"]

    demo_launch --> trail
    demo_launch --> places
    demo_launch --> quick_sim
    demo_launch --> arm
    trail_node --> trail
    trail_node --> places
    trail_node --> quick_sim
    trail_node --> arm
    trail_node --> bridge
    python_node --> quick_sim
    places --> arm
    quick_sim --> mpc
    quick_sim --> rl
    quick_sim --> arm
    quick_sim --> bridge
    mpc --> planned_slide
    mpc --> bridge
    rl --> senses
    rl --> train_pull
    rl --> arm
    rl --> bridge
    senses --> train_pull
    train_pull --> arm
    train_pull --> bridge
```

These files score and train. All of them import `shared/arm.py`, except `senses.py` and `bridge.py`, so I left it out.

```mermaid
flowchart TD
    subgraph scoring["Scoring, in evaluation/"]
        check["check.py"]
        retrace["retrace.py"]
        scoreboard["scoreboard.py"]
        tune["tune.py"]
        scores["scores.py"]
    end
    subgraph training["Training, in controllers/"]
        train_rl["rl/train_rl.py"]
        practice["rl/practice.py"]
        senses["rl/senses.py"]
        train_pull["nn_smc/train_pull.py"]
    end
    quick_sim["arena/quick_sim.py"]
    bridge["shared/bridge.py"]

    check --> scores
    check --> quick_sim
    retrace --> scores
    retrace --> quick_sim
    scoreboard --> tune
    scoreboard --> scores
    scoreboard --> quick_sim
    tune --> scores
    tune --> quick_sim
    scores --> quick_sim
    train_rl --> practice
    train_rl --> senses
    train_rl --> train_pull
    practice --> senses
    practice --> train_pull
    practice --> bridge
    senses --> train_pull
    train_pull --> bridge
    quick_sim --> bridge
```

### Classes

A C++ controller has no way to ask the dead elbow for torque. `reach` runs while everything works and returns four torques. At the snap, `Pilot` switches to `rescue`, which returns only two.

```mermaid
classDiagram
    class ControllerNode {
        act()
    }
    class Pilot {
        command()
    }
    class RescuePath {
        start()
        at()
    }
    class Controller {
        <<interface>>
        reach()
        rescue()
    }
    ControllerNode *-- Pilot
    Pilot *-- Controller
    Pilot *-- RescuePath
    Controller <|-- Smc
    Controller <|-- Pid
    Controller <|-- Lqr
    Controller <|-- HInfinity
    Controller <|-- ComputedTorque
    Controller <|-- Adaptive
    Controller <|-- Backstepping
    Controller <|-- NnSmc
```

`Mpc` and `Rl` have no base class. They only share the call `command(q, dq, time, failed, dt)`, and `Run` gives the C++ controllers the same call. In RL's training, `Draw`, `Rescue` and `Calm` inherit from `ManyArms`.

## Call graph

A solid arrow is a direct call. A dotted arrow is a call through a pointer or an object whose class is only known when the program runs. I left out small helpers where they would hide the main path.

### The referee, once per joint state

```mermaid
flowchart LR
    on_joints["RefereeNode::on_joints"]
    take_asked["RefereeNode::take_asked"]
    asked["last torque asked"]
    read_joints["read_joints"]
    hold["RefereeNode::hold"]
    at["Figure8::at"]
    draw["Figure8::draw"]
    solve["solve_elbow_up"]
    send_target["RefereeNode::send_target"]
    apply_gate["apply_gate"]
    report_push["report_push"]
    keep["RefereeNode::keep"]
    add["RunLog::add"]
    finish["RefereeNode::finish"]
    save["RunLog::save"]
    header["log_header"]

    take_asked -- "stores" --> asked
    asked -- "read by" --> on_joints
    on_joints --> read_joints
    on_joints --> hold
    on_joints --> at
    on_joints --> send_target
    on_joints --> apply_gate
    on_joints --> report_push
    on_joints --> keep
    on_joints --> finish
    hold --> at
    hold --> send_target
    hold --> apply_gate
    at --> draw
    draw --> solve
    keep --> add
    finish --> save
    save --> header
```

### One torque, from the node to the planner

Computed torque is the example here. The other C++ controllers have the same shape.

```mermaid
flowchart LR
    act["ControllerNode::act"]
    elbow_command["elbow_command"]
    command["Pilot::command"]
    reach["ComputedTorque::reach"]
    rescue["ComputedTorque::rescue"]
    way_out["ComputedTorque::way_out"]
    start["RescuePath::start"]
    path_at["RescuePath::at"]
    angle_error["angle_error"]
    inertia["ArmModel::inertia"]
    bias["ArmModel::bias"]
    calming["calming_push"]
    loose["loose_elbow_torque"]
    plan["PlannedPush::plan"]
    push_at["PlannedPush::at"]
    improve["PlannedPush::improve"]
    fly["PlannedPush::fly"]
    add_weight["FlatArm::add_weight"]
    accelerate["FlatArm::accelerate"]
    hand["FlatArm::hand"]

    act -.-> command
    elbow_command -.-> command
    command -.-> reach
    command -.-> rescue
    command --> start
    command --> path_at
    reach --> angle_error
    reach -.-> inertia
    reach -.-> bias
    rescue --> way_out
    rescue --> angle_error
    rescue -.-> inertia
    rescue -.-> bias
    rescue --> calming
    rescue --> loose
    way_out --> start
    way_out --> path_at
    way_out --> plan
    way_out --> push_at
    plan --> add_weight
    plan --> improve
    plan --> fly
    improve --> fly
    fly --> accelerate
    fly --> hand
```

`way_out` plans in the first step after the snap, follows the plan, and then settles with a `RescuePath`.

### The other planners

SMC, PID and NN-SMC:

```mermaid
flowchart LR
    smc["Smc::way_out"]
    whip_plan["Whip::plan"]
    whip_fly["Whip::fly"]
    torque_at["Whip::torque_at"]
    pid["Pid::way_out"]
    moves_plan["PlannedMoves::plan"]
    moves_improve["PlannedMoves::improve"]
    moves_fly["PlannedMoves::fly"]
    wish["PlannedMoves::wish"]
    nn["NnSmc::way_out"]
    noticed["NnSmc::noticed_kg"]
    choose["PullNet::choose"]
    start_from["PlannedPush::start_from"]
    push_plan["PlannedPush::plan"]
    step["FlatArm::step"]
    hand["FlatArm::hand"]
    accelerate["FlatArm::accelerate"]

    smc --> whip_plan
    whip_plan --> whip_fly
    whip_fly --> torque_at
    whip_fly --> step
    whip_fly --> hand
    pid --> moves_plan
    moves_plan --> moves_improve
    moves_plan --> moves_fly
    moves_improve --> moves_fly
    moves_fly --> wish
    moves_fly --> step
    moves_fly --> hand
    step --> accelerate
    nn --> noticed
    nn --> choose
    nn --> start_from
    nn --> push_plan
```

LQR and H-infinity:

```mermaid
flowchart LR
    lqr["Lqr::rescue"]
    hinf["HInfinity::rescue"]
    plan["PlannedPull::plan"]
    first["PlannedPull::first_flight"]
    improve["PlannedPull::improve"]
    worst["PlannedPull::worst_away"]
    follow["PlannedPull::follow"]
    gains["PlannedPull::solve_gains"]
    straighten["PlannedPull::straighten"]
    cost["PlannedPull::cost"]
    step["PlannedPull::step"]
    offset["PlannedPull::offset"]
    accelerate["FlatArm::accelerate"]
    hand["FlatArm::hand"]

    lqr --> plan
    hinf --> plan
    plan --> first
    plan --> improve
    plan --> worst
    plan --> follow
    follow --> gains
    first --> step
    improve --> straighten
    improve --> cost
    improve --> step
    improve --> offset
    gains --> straighten
    gains --> step
    gains --> offset
    straighten --> step
    cost --> offset
    worst --> offset
    step --> accelerate
    offset --> hand
```

### The quick simulator and the C bridge

`Run` is the Python side of the bridge, and the `elbow_` functions in `bridge.cpp` are its C side. Everything to the right of them is the same code that the ROS 2 nodes use.

```mermaid
flowchart LR
    main["quick_sim.main"]
    make["quick_sim.make_controller"]
    fly["quick_sim.fly"]
    save_run["quick_sim.save_run"]
    on_target["PythonNode.on_target"]
    mpc["Mpc.command"]
    rl["Rl.command"]
    sim_step["QuickSim.step"]
    step_arm["quick_sim.step_arm"]
    accelerate["Arm.accelerate"]
    run_command["Run.command"]
    run_gate["Run.gate"]
    run_target["Run.target"]
    elbow_command["elbow_command"]
    elbow_gate["elbow_gate"]
    elbow_target["elbow_target"]
    pilot["Pilot::command"]
    apply_gate["apply_gate"]
    report_push["report_push"]
    at["Figure8::at"]

    main --> make
    main --> fly
    main --> save_run
    fly -.-> run_command
    fly -.-> mpc
    fly -.-> rl
    on_target -.-> mpc
    on_target -.-> rl
    fly --> sim_step
    fly --> run_target
    sim_step --> step_arm
    step_arm --> accelerate
    sim_step --> run_gate
    run_command --> elbow_command
    run_gate --> elbow_gate
    run_target --> elbow_target
    elbow_command -.-> pilot
    elbow_gate --> apply_gate
    elbow_gate --> report_push
    elbow_target --> at
```

### MPC and RL

```mermaid
flowchart LR
    command["Mpc.command"]
    plan["Mpc._plan"]
    save["Mpc._save"]
    target["Run.target"]
    torque["PlannedSlide.torque"]
    start["PlannedSlide._start"]
    look["PlannedSlide._look"]
    rest["PlannedSlide._plan_the_rest"]
    settle["PlannedSlide._settle"]
    guess["PlannedSlide._guess"]
    solve["PlannedSlide._solve"]

    command -- "drawing" --> plan
    command -- "after the snap" --> save
    plan --> target
    save --> torque
    torque --> start
    torque --> look
    torque --> rest
    torque --> settle
    start --> guess
    start --> solve
    rest --> solve
```

```mermaid
flowchart LR
    command["Rl.command"]
    draw["Rl._draw"]
    begin["Rl._start_rescue"]
    measure["Rl._measure"]
    choose["Rl._choose"]
    look["Weigher.look"]
    target["Run.target"]
    feel_draw["senses.feel_draw"]
    feel_rescue["senses.feel_rescue"]
    feel_calm["senses.feel_calm"]
    think["senses.think"]
    old_line["senses.old_line"]
    benchmark["senses.measure"]
    torque_for["senses.torque_for"]

    command -- "drawing" --> draw
    command -- "after the snap" --> begin
    command --> measure
    command --> choose
    draw --> look
    draw --> target
    draw --> feel_draw
    draw --> think
    draw --> torque_for
    look --> torque_for
    begin --> old_line
    measure --> benchmark
    choose --> feel_rescue
    choose --> feel_calm
    choose --> think
```

### Scoring

All four tools end in the same `worst_stray`, so there is only one definition of the benchmark.

```mermaid
flowchart LR
    retrace["retrace.main"]
    torque_score["retrace.torque_score"]
    best_step["retrace.best_step"]
    fly_one["retrace.fly_one"]
    rescue_links["retrace.rescue_links"]
    check["check.main"]
    read_run["check.read_run"]
    measure["check.measure"]
    board["scoreboard.main"]
    collect["scoreboard.collect"]
    summarise["scoreboard.summarise"]
    tune["tune.main"]
    try_gains["tune.try_gains"]
    fly["quick_sim.fly"]
    save_run["quick_sim.save_run"]
    score_run["scores.score_run"]
    drawing["scores.drawing_scores"]
    rescue["scores.rescue_scores"]
    effort["scores.effort_scores"]
    worst["scores.worst_stray<br/>the benchmark"]

    retrace -.-> fly_one
    retrace --> torque_score
    torque_score --> best_step
    torque_score -.-> fly_one
    fly_one --> rescue_links
    fly_one --> worst
    rescue_links --> fly
    check --> read_run
    read_run --> measure
    measure --> worst
    board --> fly
    board --> save_run
    board --> collect
    board --> summarise
    collect --> score_run
    tune --> try_gains
    try_gains --> fly
    try_gains --> score_run
    score_run --> drawing
    score_run --> rescue
    score_run --> effort
    rescue --> worst
```

### Training the networks

NN-SMC's pull network learns from a teacher that searches for good pulls:

```mermaid
flowchart LR
    main["train_pull.main"]
    train["train_pull.train"]
    teach["train_pull.teach"]
    seek["train_pull.seek"]
    judge["train_pull.judge"]
    decode["train_pull.decode"]
    fly["train_pull.fly"]
    accelerate["train_pull.accelerate"]
    think["PullNet.think"]
    lesson["PullNet.lesson"]
    adam["Adam.step"]
    exam["train_pull.exam"]
    snaps["Practice.snaps"]
    save["train_pull.save<br/>writes pull_net.yaml"]

    main --> train
    main --> save
    train --> teach
    train --> exam
    train --> snaps
    teach -.-> seek
    teach --> judge
    teach --> think
    teach --> lesson
    teach --> adam
    seek --> judge
    judge --> decode
    judge --> fly
    fly --> accelerate
    exam --> snaps
    exam --> think
    exam --> judge
```

I train RL's three networks one lesson after the other, with PPO from Stable-Baselines3:

```mermaid
flowchart TD
    main["train_rl.main"]
    train["train_rl.train"]
    learn["train_rl.learn"]
    ppo["PPO.learn<br/>Stable-Baselines3"]
    rollout["Coach._on_rollout_start"]
    hold["Coach.hold_exam"]
    layers["train_rl.policy_layers"]
    exam["train_rl.exam"]
    fly_rescue["train_rl.fly_rescue"]
    find_ends["train_rl.find_ends"]
    save_net["train_rl.save_net<br/>writes policy.npz"]
    step_wait["ManyArms.step_wait"]
    draw["Draw.act"]
    rescue["Rescue.act"]
    calm["Calm.act"]
    move["ManyArms.move"]

    main --> train
    train --> learn
    train --> find_ends
    train --> save_net
    learn --> ppo
    ppo -.-> rollout
    ppo -.-> step_wait
    rollout --> hold
    hold --> layers
    hold --> exam
    exam --> fly_rescue
    exam --> step_wait
    find_ends --> fly_rescue
    fly_rescue --> step_wait
    step_wait -.-> draw
    step_wait -.-> rescue
    step_wait -.-> calm
    draw --> move
    rescue --> move
    calm --> move
```

## Tables

### Topics

All topics between the nodes keep only the newest message (a queue of 1).

| Topic | Type | From | To | Rate, configured | Content |
|---|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` | referee, controller, trail, `robot_state_publisher` | 1000 Hz | Angles (rad) and speeds (rad/s) |
| `/arm/reference` | `trajectory_msgs/msg/JointTrajectoryPoint` | referee | controller | 1000 Hz, one per joint state | Target angles, speeds, accelerations, and the run time |
| `/arm/elbow_failed` | `std_msgs/msg/Bool` | referee | controller, trail | 1000 Hz, one per joint state | True from the snap onwards |
| `/arm/torque_cmd` | `std_msgs/msg/Float64MultiArray` | controller | referee | 1000 Hz, one per target | Four torques asked, N m |
| `/arm/compute_us` | `std_msgs/msg/Float64` | controller | referee | 1000 Hz, one per target | Time the controller needed, µs |
| `/torque/commands` | `std_msgs/msg/Float64MultiArray` | referee | `torque` (`forward_command_controller`) | 1000 Hz, one per joint state | Four torques after the gate, plus the outside push in `disturbed` |
| `/arm/torque_applied` | `std_msgs/msg/Float64MultiArray` | referee | nobody here, for plots | 1000 Hz once the controller answers | Four torques after the gate, without the outside push |
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` | nodes on simulated time | not set here, Gazebo decides | Simulated time |

A controller that needs longer than 1 ms answers less often. By design, MPC's node drops the messages that arrive while it plans.

### Rates

These are the rates I configured.

| What | Rate | Set in |
|---|---|---|
| Gazebo physics | 1000 Hz (1 ms steps) | `params.yaml`, `fixed.control.rate_hz`, used by `arena.sdf.xacro` |
| ros2_control | 1000 Hz | `motors.yaml`, `update_rate` |
| Quick simulator | 1000 Hz | `params.yaml`, `fixed.control.rate_hz` |
| The eight C++ controllers | 1000 Hz | One answer per target |
| MPC, planning while drawing | every 30 ms | `tunable.mpc.solve_every_s` |
| MPC, planning the pull again | every 50 ms | `tunable.mpc.slide.solve_every_s` |
| MPC, planning while settling | every 40 ms | `tunable.mpc.settle.solve_every_s` |
| RL's drawing network | 100 Hz | `tunable.rl.draw.control_step_s` |
| RL's rescue and calm networks | 50 Hz | `tunable.rl.rescue` and `tunable.rl.calm`, `control_step_s` |
| Log | 200 Hz (every 5 steps) | `fixed.scoring.log_every_steps` |

MPC and RL still answer every target in between. MPC holds or reads out its last plan. RL keeps its last network answer and updates the rest of its torque every step.

### Latency budget

My budget from a joint measurement to the torque that reacts to it is 2 ms. It follows from the 1 kHz loop, where one step is 1 ms.

| Part | Budget | Basis |
|---|---|---|
| Measure, publish `/joint_states`, referee sends the target | shares step n | Design |
| Controller works out the torque and publishes it | rest of step n, so less than 1 ms | Design |
| Referee gates the torque at the next joint state | step n+1 | Design |
| ros2_control hands it to the physics | by step n+2 | Design |
| **Total, sensor to action** | **2 steps = 2 ms** | Design, `fixed.control.quick_sim_delay_steps: 2` |

The quick simulator always delays by exactly 2 ms. The referee warns once if joint states come more than 5 ms apart. The log keeps the average and the worst compute time (`compute_us`, `compute_worst_us`).

In a normal step the eight C++ controllers take about 0.01 ms and RL about 0.04 ms, so they fit in the 1 ms step. The first step after the snap doesn't fit, except for RL. These compute times come from the quick simulator, on development machines:

| Controller | Planning at the snap | Fits in 1 ms? |
|---|---|---|
| SMC | 15 to 31 ms | no |
| PID | 14 to 20 ms | no |
| LQR | 17 to 20 ms | no |
| H-infinity | 15 to 25 ms | no |
| Computed torque | 5 to 37 ms, up to 81 ms at other spots on the 8 | no |
| Adaptive | 4 to 15 ms, up to 60 ms at other spots on the 8 | no |
| Backstepping | 15 to 47 ms on a busy machine | no |
| NN-SMC | 3 to 16 ms, up to 37 ms on a busy machine | no |
| MPC | 14 to 35 ms, then up to 24 ms for each new plan. While drawing, about 14 ms per plan | no |
| RL | none, about 0.04 ms per answer | yes |

The scores don't include this delay, because the quick simulator waits for the plan. Without that wait, the arm would keep its last torque while the controller plans. With 20 ms of this added in the quick simulator, the average stray of the eight controllers tested this way (all but SMC and LQR) grew by 0.4 to 1.2 cm.

### Planners

Each controller has its own block of planner settings in `params.yaml`, even when it reuses another controller's planner.

| Controller | Planner | What it searches for | If no plan fits | Then |
|---|---|---|---|---|
| SMC | `Whip` | Shoulder torques. Random tries, the best ones shape the next round | Its own smooth pull, `tunable.smc.pull` | Settle |
| PID | `PlannedMoves` | Shoulder speeds to ask for, each flown with the same PID | The shared `RescuePath` | Settle |
| LQR | `PlannedPull` | Shoulder torques, by solving LQR again and again along the motion. A last pass gives the gains that hold the plan | Its own smooth pull, `tunable.lqr.spare_path` | Settle, with its rescue gains |
| H-infinity | `PlannedPull`, reused from LQR | The same search with its own settings. The gains also expect the worst push | Its own smooth pull, `tunable.h_infinity.spare_path` | Settle, with its rescue gains |
| Computed torque | `PlannedPush` | Shoulder accelerations. Random tries, the best ones shape the next round | The shared `RescuePath` | Settle |
| Adaptive | `PlannedPush`, reused | The same, on an arm that carries the weight it has learned | The shared `RescuePath` | Settle |
| Backstepping | `PlannedPush`, reused | The same, with its own settings | The shared `RescuePath` | Settle |
| NN-SMC | `PullNet`, then `PlannedPush`, reused | The network offers five first pulls, and the search improves them. The arm carries the weight it has noticed | The shared `RescuePath` | Settle |
| MPC | `PlannedSlide` | Shoulder torques and how long the pull takes, solved with CasADi and IPOPT. Plans the rest again every 50 ms | Its settling planner | Settling planner |
| RL | none | The rescue network gives a shoulder torque every 20 ms | Not needed | Calm network |

- By "settle" I mean a second `RescuePath` with the controller's own `settle` settings. It brakes the shoulder and calms the loose forearm.
- `Pilot` hands every C++ controller the shared `RescuePath`, set by `tunable.rescue_path`. SMC, LQR and H-infinity ignore it. The other five only use it when no plan fits.
- The four C++ planners share one `FlatArm`. It reads its constants from `ArmModel`, so there is still only one arm. Tests compare it with the full model.

### Files and functions

These tables list every source file with its functions. "Uses" lists the project files that a file includes or imports.

I left constructors out, because they mostly read settings and build parts. A few do more:

- `Lqr` and `HInfinity` solve their Riccati equations.
- `Mpc` and `PlannedSlide` build their solvers.
- `PullNet` (C++) and `Rl` load their trained networks.

#### `arena/`

| File | Functions | Uses |
|---|---|---|
| `figure8.hpp`<br>`figure8.cpp`<br>The job: reach the middle, then draw upright 8s | `solve_elbow_up`: joint angles that put the hand at a point<br>`Figure8::at`: where every joint should be at a given time<br>`Figure8::pose`: resting pose at one spot of the 8<br>`Figure8::snap_time`: when the elbow dies<br>`Figure8::draw`: angles, speeds and accelerations on the 8<br>`smooth_step`: soft start and stop for the reach<br>`flat`: puts shoulder and elbow values into a four-joint target | `params.hpp`, `types.hpp` |
| `gate.hpp`<br>`gate.cpp`<br>The gate between controller and motors, the same for all | `apply_gate`: limits every torque, and cuts the elbow after the snap<br>`report_push`: outside push for the `disturbed` scenario | `params.hpp`, `types.hpp` |
| `run_log.hpp`<br>`run_log.cpp`<br>Writes a Gazebo run in the quick simulator's format | `log_header`: column names<br>`RunLog::add`: keeps one row<br>`RunLog::save`: writes `timeseries.csv` and `meta.json` | `types.hpp` |
| `referee_node.cpp`<br>ROS 2 node `referee` | `RefereeNode::take_asked`: keeps the newest torque from the controller<br>`RefereeNode::on_joints`: one control step<br>`RefereeNode::hold`: keeps the arm folded until the controller answers<br>`RefereeNode::send_target`: publishes the snap flag and the target<br>`RefereeNode::send`: publishes four torques<br>`RefereeNode::keep`: logs every fifth step<br>`RefereeNode::finish`: saves the run and shuts down<br>`main`: starts the node | `arm_model.hpp`, `figure8.hpp`, `gate.hpp`, `joint_reader.hpp`, `run_log.hpp` |
| `demo.launch.py`<br>Starts one run in Gazebo | `start`: builds the world, the ten arms and the nodes<br>`generate_launch_description`: the choices on the command line | `arm.py`, `places.py`, `quick_sim.py`, `trail.py` |
| `places.py`<br>Where the ten arms stand | `arm_places`: place, direction and waiting pose of every arm | `arm.py` |
| `quick_sim.py`<br>The arena without Gazebo. Class `QuickSim` | `step_arm`: moves the arm on by 1 ms<br>`make_controller`: any of the ten controllers, by name<br>`QuickSim.reset`: back to the start<br>`QuickSim.time`: seconds since the start<br>`QuickSim.failed`: is the elbow dead?<br>`QuickSim.step`: delay, gate, then one step of the arm<br>`fly`: one full run, logged<br>`save_run`: writes the run's two files<br>`main`: one run from the command line | `arm.py`, `bridge.py`, `mpc.py`, `rl.py` |
| `trail.py`<br>Shapes to draw in the Gazebo window | `to_world`: from the arm's frame to the world<br>`old_line`: the piece of the forearm's old line to draw, up to 1 m from the shoulder<br>`turn_z_to`: rotation that points a tube along a line<br>`_colour`: colour as Gazebo text<br>`line_marker`: a line through many points<br>`tube_marker`: a see-through tube<br>`marker_list`: several shapes in one request<br>`plot_3d_block`: a Gazebo panel that traces a point | none |
| `trail_node.py`<br>ROS 2 node `trail`. Classes `Painter`, `TrailNode` | `Painter.draw`: puts a drawing in the queue<br>`Painter._send_all`: sends drawings to Gazebo in the background<br>`TrailNode.on_joints`: keeps the newest angles<br>`TrailNode.on_failed`: draws the old line at the snap<br>`main`: starts the node | `arm.py`, `bridge.py`, `places.py`, `quick_sim.py`, `trail.py` |

#### `controllers/shared/`

| File | Functions | Uses |
|---|---|---|
| `types.hpp`<br>Small shared types: `ArmState`, `Target`, `RescueTarget` | `angle_error`: wanted minus real angle, the short way round | none |
| `params.hpp`<br>`params.cpp`<br>Reads `params.yaml` for C++ | `Params::number`: one number by its dotted name<br>`Params::list`: a list of a known length<br>`Params::find`: looks a name up, and throws if it's missing | none |
| `arm_model.hpp`<br>`arm_model.cpp`<br>The arm's equations, from the URDF with Pinocchio | `ArmModel::inertia`: how hard each joint is to speed up<br>`ArmModel::bias`: torque for weight and swinging forces<br>`ArmModel::coriolis`: swinging forces as a matrix<br>`ArmModel::accelerate`: what the arm does under a torque<br>`ArmModel::hand`: position and movement of the hand<br>`ArmModel::elbow`: the same for the elbow<br>`ArmModel::linearise`: straight-line model around a pose<br>`ArmModel::point`: shared by `hand` and `elbow`<br>`ArmModel::to_pinocchio`: angles in Pinocchio's form<br>`load`: reads the URDF and checks the four joints<br>`loose_elbow_torque`: base and shoulder torque with a loose elbow<br>`calming_push`: how to move to brake the loose forearm | `types.hpp` |
| `flat_arm.hpp`<br>`flat_arm.cpp`<br>The arm reduced to shoulder and loose elbow, for planning | `FlatArm::add_weight`: hangs extra weight on it<br>`FlatArm::accelerate`: what it does under a shoulder torque<br>`FlatArm::step`: one small time step<br>`FlatArm::hand`: where the hand is | `arm_model.hpp`, `types.hpp` |
| `rescue_path.hpp`<br>`rescue_path.cpp`<br>A smooth pull of the shoulder | `RescuePath::start`: starts from the arm's real angle and speed<br>`RescuePath::at`: where base and shoulder should be<br>`RescuePath::target_shoulder`: where the shoulder ends up | `params.hpp`, `types.hpp` |
| `riccati.hpp`<br>`riccati.cpp`<br>The maths behind LQR and H-infinity | `solve_riccati`: solves the Riccati equation | none |
| `controller.hpp`<br>`controller.cpp`<br>The interface `Controller`, and `Pilot` | `Controller::reach`: torque while everything works<br>`Controller::rescue`: torque after the snap<br>`make_controller`: builds one of the eight, by name<br>`Pilot::command`: calls `reach`, then `rescue` from the snap on | `adaptive.hpp`, `arm_model.hpp`, `backstepping.hpp`, `computed_torque.hpp`, `h_infinity.hpp`, `lqr.hpp`, `nn_smc.hpp`, `params.hpp`, `pid.hpp`, `rescue_path.hpp`, `smc.hpp`, `types.hpp` |
| `joint_reader.hpp`<br>Joint order for ROS messages | `read_joints`: sorts `/joint_states` into our order | `types.hpp` |
| `controller_node.cpp`<br>ROS 2 node `controller` for the eight C++ controllers | `ControllerNode::act`: target in, torque and compute time out<br>`main`: starts the node | `controller.hpp`, `joint_reader.hpp` |
| `bridge.hpp`<br>`bridge.cpp`<br>C functions, so Python can run the C++ code | `elbow_open`: starts a run, with a controller or without<br>`elbow_close`: ends it<br>`elbow_error`: why the last call failed<br>`elbow_target`: figure 8 target at a time<br>`elbow_snap_time`: when the elbow dies<br>`elbow_command`: torque from the controller<br>`elbow_gate`: gate and outside push<br>`elbow_log_header`: column names of a Gazebo log<br>`guarded`: turns C++ errors into a return value<br>`run`: checks the handle | `controller.hpp`, `figure8.hpp`, `gate.hpp`, `run_log.hpp` |
| `bridge.py`<br>Python side of the bridge. Class `Run` | `find_library`: finds `libbroken_elbow.so`<br>`_load`: opens it and sets the types<br>`log_header`: column names from C++<br>`_floats`: array to C pointer<br>`Run.__del__`: frees the C++ side<br>`Run._check`: turns a failure into a Python error<br>`Run.target`: figure 8 target at a time<br>`Run.snap_time`: when the elbow dies<br>`Run.command`: torque from the C++ controller<br>`Run.gate`: gate and outside push | none |
| `arm.py`<br>Numbers, URDF and arm equations for Python. Class `Arm` | `load_params`: reads `params.yaml`<br>`load_urdf`: the arm as URDF text, normal or heavy<br>`Arm._full`: angles in Pinocchio's form<br>`Arm.inertia`: how hard each joint is to speed up<br>`Arm.bias`: torque for weight and swinging forces<br>`Arm.accelerate`: what the arm does under a torque<br>`Arm.link2`: where elbow and hand are<br>`still_arm_pose`: waiting pose of a still arm<br>`still_arm_links`: the next arm's links, for the crash check | none |
| `python_node.py`<br>ROS 2 node `controller` for MPC and RL. Class `PythonNode` | `PythonNode.on_joints`: keeps the newest angles and speeds<br>`PythonNode.on_failed`: keeps the snap flag<br>`PythonNode.on_target`: target in, torque and compute time out<br>`main`: starts the node | `quick_sim.py` |

#### The eight C++ controllers, in `controllers/`

| File | Functions | Uses |
|---|---|---|
| `smc/smc.hpp`<br>`smc/smc.cpp`<br>Sliding mode control | `Smc::reach`: sliding surface plus the arm model<br>`Smc::rescue`: the same idea with two motors<br>`Smc::way_out`: whip, then settle, or a smooth pull | `controller.hpp`, `whip.hpp` |
| `smc/whip.hpp`<br>`smc/whip.cpp`<br>SMC's planner | `Whip::plan`: searches for the best shoulder torques<br>`Whip::fly`: flies one try on the flat arm<br>`Whip::torque_at`: torque between two planned points<br>`Whip::at`: the plan at a given time<br>`Whip::length`: how long the plan takes<br>`Whip::stray`: the plan's own guess of the worst stray | `flat_arm.hpp`, `params.hpp`, `types.hpp` |
| `pid/pid.hpp`<br>`pid/pid.cpp`<br>One PID per joint, the baseline | `Pid::reach`: PID on four joints<br>`Pid::rescue`: PID on base and shoulder<br>`Pid::way_out`: planned move, then settle, or the shared path | `controller.hpp`, `planned_moves.hpp` |
| `pid/planned_moves.hpp`<br>`pid/planned_moves.cpp`<br>PID's planner | `PlannedMoves::plan`: picks the best first move and improves it<br>`PlannedMoves::improve`: random search around it<br>`PlannedMoves::fly`: flies one move with the same PID on the flat arm<br>`PlannedMoves::wish`: wanted shoulder angle and speed in a move<br>`PlannedMoves::at`: the plan at a given time<br>`PlannedMoves::length`: how long the plan takes<br>`PlannedMoves::stray`: the plan's own guess of the worst stray | `flat_arm.hpp`, `params.hpp`, `types.hpp` |
| `lqr/lqr.hpp`<br>`lqr/lqr.cpp`<br>Best straight-line feedback around a pose | `Lqr::reach`: fixed gains around the crossing of the 8<br>`Lqr::rescue`: holds the arm on the planned pull<br>`Lqr::swing_up`: shoulder up after the pull, or without one<br>`costs`: cost numbers as a matrix<br>`offset`: angles and speeds in one column | `controller.hpp`, `figure8.hpp`, `planned_pull.hpp`, `riccati.hpp` |
| `lqr/planned_pull.hpp`<br>`lqr/planned_pull.cpp`<br>Planner of LQR and H-infinity | `PlannedPull::plan`: improves three first motions and keeps the best<br>`PlannedPull::first_flight`: flies a first motion<br>`PlannedPull::improve`: LQR again and again along the motion<br>`PlannedPull::straighten`: one step as a straight-line model<br>`PlannedPull::step`: one time step on the flat arm<br>`PlannedPull::offset`: how far the hand is off the line and along it<br>`PlannedPull::worst_away`: worst stray of a motion<br>`PlannedPull::cost`: how good a motion is<br>`PlannedPull::follow`: finds gains that hold the plan<br>`PlannedPull::solve_gains`: those gains for one push strength<br>`PlannedPull::at`: the plan at a given time<br>`PlannedPull::length`: how long the plan takes<br>`PlannedPull::stray`: the plan's own guess of the worst stray | `flat_arm.hpp`, `params.hpp`, `types.hpp` |
| `h_infinity/h_infinity.hpp`<br>`h_infinity/h_infinity.cpp`<br>Like LQR, but ready for the worst push | `HInfinity::reach`: fixed gains around the crossing of the 8<br>`HInfinity::rescue`: holds the arm on the planned pull<br>`HInfinity::swing_up`: shoulder up after the pull, or without one<br>`costs`: cost numbers as a matrix<br>`offset`: angles and speeds in one column<br>`check_gamma`: throws if `gamma` is too small | `controller.hpp`, `figure8.hpp`, `planned_pull.hpp`, `riccati.hpp` |
| `computed_torque/computed_torque.hpp`<br>`computed_torque/computed_torque.cpp`<br>Cancels the arm's own forces, then acts like a spring and a brake | `ComputedTorque::reach`: four joints<br>`ComputedTorque::rescue`: base and shoulder<br>`ComputedTorque::way_out`: planned push, then settle, or the shared path | `controller.hpp`, `planned_push.hpp` |
| `computed_torque/planned_push.hpp`<br>`computed_torque/planned_push.cpp`<br>Planner of computed torque, adaptive, backstepping and NN-SMC | `PlannedPush::plan`: picks the best first push and improves it<br>`PlannedPush::improve`: random search around it<br>`PlannedPush::fly`: flies one push on the flat arm<br>`PlannedPush::start_from`: other first pushes, from the network<br>`PlannedPush::at`: the plan at a given time<br>`PlannedPush::length`: how long the plan takes<br>`PlannedPush::stray`: the plan's own guess of the worst stray | `flat_arm.hpp`, `params.hpp`, `types.hpp` |
| `adaptive/adaptive.hpp`<br>`adaptive/adaptive.cpp`<br>Learns extra weight while it runs | `Adaptive::reach`: controls four joints and learns<br>`Adaptive::rescue`: controls two joints with the learned weight<br>`Adaptive::way_out`: planned push, then settle, or the shared path<br>`Adaptive::learn`: updates the learned weight<br>`Adaptive::learned_mass`: what it has learned, kg<br>`torque_per_kg`: torque that 1 kg causes | `controller.hpp`, `planned_push.hpp` |
| `backstepping/backstepping.hpp`<br>`backstepping/backstepping.cpp`<br>Angle error picks a speed, speed error picks a torque | `Backstepping::reach`: both stages, four joints<br>`Backstepping::rescue`: both stages, base and shoulder<br>`Backstepping::way_out`: planned push, then settle, or the shared path | `controller.hpp`, `planned_push.hpp` |
| `nn_smc/nn_smc.hpp`<br>`nn_smc/nn_smc.cpp`<br>SMC plus a network that learns online, and one that picks the pull | `NnSmc::reach`: SMC plus the learned torque<br>`NnSmc::rescue`: SMC with two motors and the noticed weight<br>`NnSmc::way_out`: chosen pull, then settle, or the shared path<br>`NnSmc::feel`: inputs of the online network<br>`NnSmc::network_torque`: the online network's share<br>`NnSmc::noticed_kg`: hidden weight that would explain it<br>`torque_per_kg`: torque that 1 kg causes | `controller.hpp`, `planned_push.hpp`, `pull_net.hpp` |
| `nn_smc/pull_net.hpp`<br>`nn_smc/pull_net.cpp`<br>The trained network that picks the first pulls | `PullNet::choose`: five pulls for this snap<br>`PullNet::limit`: motor limit it was trained for | `params.hpp`, `planned_push.hpp`, `types.hpp` |

#### MPC and RL, in `controllers/`

| File | Functions | Uses |
|---|---|---|
| `mpc/mpc.py`<br>Plans ahead again and again. Class `Mpc` | `arm_equations`: the arm's equations as CasADi formulas<br>`build_planner`: the planning problem for the figure 8<br>`Mpc.reset`: forgets the last plan<br>`Mpc.command`: torque from the newest plan<br>`Mpc._plan`: plans the next steps of the 8<br>`Mpc._save`: base holds still, shoulder follows `PlannedSlide` | `bridge.py`, `planned_slide.py` |
| `mpc/planned_slide.py`<br>MPC's way out. Class `PlannedSlide` | `flat_arm`: formulas of the arm with a loose elbow<br>`_motion`: rule that links two planned steps<br>`build_slide_planner`: the problem of the whole pull<br>`build_settle_planner`: the problem of calming the arm<br>`build_try`: flies a first guess<br>`PlannedSlide.reset`: forgets everything<br>`PlannedSlide.torque`: shoulder torque now<br>`PlannedSlide._start`: first plan, at the snap<br>`PlannedSlide._look`: distance slid, and worst stray so far<br>`PlannedSlide._guess`: flies and rates a first guess<br>`PlannedSlide._solve`: solves one plan<br>`PlannedSlide._plan_the_rest`: plans the rest again<br>`PlannedSlide._settle`: plans the calming | none |
| `rl/rl.py`<br>Runs the trained networks. Classes `Rl`, `Weigher` | `Weigher.look`: notices hidden weight at the hand<br>`Rl.command`: torque now<br>`Rl._draw`: arm model plus the drawing network<br>`Rl._start_rescue`: remembers the old line<br>`Rl._measure`: distance slid and stray, and when to calm<br>`Rl._choose`: asks the rescue or the calm network | `arm.py`, `bridge.py`, `senses.py`, `train_pull.py` |
| `rl/senses.py`<br>What the networks feel, the same in practice and in real runs | `one_kilo`: what 1 kg at the hand adds to the flat arm<br>`torque_for`: torque that a motion takes<br>`accelerate`: what many flat arms do under a torque<br>`hand`: where the hands are<br>`old_line`: the forearm's line at the snap<br>`measure`: distance slid and stray<br>`feel_draw`: inputs of the drawing network<br>`feel_rescue`: inputs of the rescue network<br>`feel_calm`: inputs of the calm network<br>`think`: one network's answer<br>`load_nets`: reads `policy.npz` | `train_pull.py` |

#### Training the networks, in `controllers/`

| File | Functions | Uses |
|---|---|---|
| `nn_smc/train_pull.py`<br>Trains `pull_net.yaml`. Classes `PullNet`, `Practice`, `Adam`, `Lessons` | `flat_arm`: Python twin of `flat_arm.cpp`<br>`accelerate`: what many flat arms do<br>`hang_weight`: flat arms with hidden weight<br>`fly`: rates many pulls at once<br>`decode`: network answer to pull<br>`PullNet.think`: inputs in, answers out<br>`PullNet.lesson`: backpropagation<br>`Practice.at`: state of the arm at a spot of the 8<br>`Practice.snaps`: random snaps with hidden weights<br>`first_pulls`: the pulls to start from<br>`Adam.step`: one correction of the network<br>`judge`: rates answers of the network<br>`seek`: the teacher's search for good pulls<br>`teach`: teacher and network take turns<br>`exam`: score on fresh snaps<br>`train`: the whole training<br>`save`: writes `pull_net.yaml`<br>`main`: training from the command line | `arm.py`, `bridge.py` |
| `rl/practice.py`<br>Thousands of flat arms to practise on. Classes `ManyArms`, `Draw`, `Rescue`, `Calm` | `stray_cost`: price of a stray<br>`link_gap`: distance between two links<br>`clear_gap`: air left to the next arm<br>`ManyArms.hang`: gives arms a hidden weight<br>`ManyArms.move`: one small step for all arms<br>`ManyArms.reset`: all arms start again<br>`ManyArms.step_async`: keeps the networks' choices<br>`ManyArms.step_wait`: one choice for every arm, with its reward<br>`ManyArms.close`: asked for by Stable-Baselines3, does nothing<br>`ManyArms.get_attr`: asked for by Stable-Baselines3<br>`ManyArms.set_attr`: asked for by Stable-Baselines3<br>`ManyArms.env_method`: asked for by Stable-Baselines3<br>`ManyArms.env_is_wrapped`: asked for by Stable-Baselines3<br>`Draw.target`: where every arm should be<br>`Draw.start`: starts somewhere on the 8<br>`Draw.feel`: inputs of the drawing network<br>`Draw.act`: follows the 8, with reward<br>`Rescue.put`: lets some elbows die now<br>`Rescue.start`: fresh snaps, some in the middle of a pull<br>`Rescue.wander`: makes those middle states<br>`Rescue.feel`: inputs of the rescue network<br>`Rescue.act`: pulls, with the benchmark as reward<br>`Calm.gap`: air left to the next arm<br>`Calm.start`: starts where a rescue ended<br>`Calm.feel`: inputs of the calm network<br>`Calm.act`: calms, with reward | `arm.py`, `bridge.py`, `senses.py`, `train_pull.py` |
| `rl/train_rl.py`<br>Trains `policy.npz`. Class `Coach` | `fly_rescue`: one pull per snap, without noise<br>`policy_layers`: the numbers of a trained network<br>`exam`: grades a network<br>`Coach._on_step`: lets the training go on<br>`Coach._on_rollout_start`: lowers the noise, holds exams<br>`Coach._on_training_end`: last exam<br>`Coach.hold_exam`: keeps the best network<br>`learn`: one lesson, in stages<br>`load_layers`: puts a kept network back<br>`find_ends`: where rescues end, for the calm lesson<br>`save_net`: writes one network<br>`train`: all lessons<br>`main`: training from the command line | `arm.py`, `practice.py`, `senses.py`, `train_pull.py` |

#### `evaluation/`

| File | Functions | Uses |
|---|---|---|
| `scores.py`<br>Turns a run into scores | `columns`: one kind of value for all joints<br>`gap_between`: distance between two links<br>`worst_stray`: the benchmark<br>`drawing_scores`: how clean the 8 is<br>`rescue_scores`: crash, closest pass, stray, sway<br>`effort_scores`: torque, shaking, compute time<br>`score_run`: all scores of one run | `arm.py`, `quick_sim.py` |
| `retrace.py`<br>Flies and prints the benchmark | `rescue_links`: one flight, elbow and hand after the snap<br>`fly_one`: one benchmark number<br>`to_table`: all controllers side by side<br>`best_step`: when more torque stops helping<br>`torque_score`: same gains, higher and higher limits<br>`main`: both scores from the command line | `arm.py`, `quick_sim.py`, `scores.py` |
| `check.py`<br>Compares saved runs with `expected.yaml` | `measure`: the benchmark on a saved log<br>`read_run`: one saved run<br>`to_table`: expected beside measured<br>`main`: the check from the command line | `arm.py`, `quick_sim.py`, `scores.py` |
| `scoreboard.py`<br>Writes the comparison of all controllers | `collect`: scores every saved run<br>`summarise`: one line per controller<br>`to_markdown`: the table as Markdown<br>`main`: writes `scoreboard.csv` and `scoreboard.md` | `arm.py`, `quick_sim.py`, `scores.py`, `tune.py` |
| `tune.py`<br>Tries new gains without changing `params.yaml` | `with_changes`: a copy of the numbers with new gains<br>`table`: old and new scores side by side<br>`try_gains`: flies every case<br>`draw_plot`: one picture per try<br>`main`: the tuning bench from the command line | `arm.py`, `quick_sim.py`, `scores.py` |

### Tests

I keep each test file beside the code it checks. The numbers count test functions, and some Python tests run for several cases.

| File | Tests | What it checks |
|---|---|---|
| `arena/test_arena.cpp` | 6 | Figure 8, gate and outside pushes |
| `arena/test_arm_urdf.py` | 4 | Joints, reach and equations of the URDF |
| `arena/test_places.py` | 4 | The circle of ten arms, and equal log columns in both simulators |
| `arena/test_trail.py` | 6 | Shapes for the Gazebo window |
| `controllers/shared/test_shared.cpp` | 9 | Params, arm model, loose elbow torque, Riccati, rescue path |
| `controllers/shared/test_arm.hpp` | 0 | No tests: helpers for all C++ tests, such as `fly`, `test_arm` and `expect_sane` |
| `controllers/smc/test_smc.cpp` | 8 | SMC's formula, and `Whip` |
| `controllers/pid/test_pid.cpp` | 8 | PID, its limit, and `PlannedMoves` |
| `controllers/lqr/test_lqr.cpp` | 7 | LQR and `PlannedPull` |
| `controllers/h_infinity/test_h_infinity.cpp` | 8 | Gamma, pushes, and `PlannedPull` with H-infinity gains |
| `controllers/computed_torque/test_computed_torque.cpp` | 8 | Computed torque and `PlannedPush` |
| `controllers/adaptive/test_adaptive.cpp` | 9 | Learning the weight, and planning with it |
| `controllers/backstepping/test_backstepping.cpp` | 5 | Error energy goes down, and it follows its plan |
| `controllers/nn_smc/test_nn_smc.cpp` | 8 | Online network, noticed weight, and `PullNet` |
| `controllers/nn_smc/test_train_pull.py` | 4 | Flat arm, backpropagation, train and save |
| `controllers/mpc/test_mpc.py` | 5 | Formulas match the URDF, and the slide planner |
| `controllers/rl/test_rl.py` | 7 | Practice arms, rewards, train, save and load |
| `evaluation/test_scores.py` | 6 | Known answers for the scores, crash check, scoreboard |
| `evaluation/test_retrace.py` | 8 | Benchmark and torque score, and every rescue beats giving up |
| `evaluation/test_check.py` | 6 | Missing, old, mixed and broken runs |

### Other files

| File | What it is |
|---|---|
| `params.yaml` | Every number. Gains are under `tunable`, everything that must be the same for all is under `fixed` |
| `arena/arm.urdf.xacro` | The arm: live with four motors, or frozen in its waiting pose |
| `arena/arena.sdf.xacro` | The Gazebo world: floor, light, physics step |
| `arena/motors.yaml` | ros2_control settings: 1000 Hz, torque straight to the four joints |
| `arena/gui.config` | Gazebo window layout |
| `controllers/nn_smc/pull_net.yaml` | NN-SMC's trained pull network, written by `train_pull.py` |
| `controllers/rl/policy.npz` | RL's three trained networks, written by `train_rl.py` |
| `evaluation/expected.yaml` | Expected stray per controller and snap, from the quick simulator |
| `CMakeLists.txt` | Builds `libbroken_elbow.so`, the two C++ nodes and the C++ tests. Without ROS 2 it skips the nodes |
| `package.xml`, `requirements.txt` | ROS 2 and Python dependencies |
| [`docs/decisions/`](decisions) | Why the project is built this way, one short record per decision |
| `media/` | Pictures and the video clip for the README |
