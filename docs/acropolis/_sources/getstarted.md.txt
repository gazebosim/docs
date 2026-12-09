# Getting Started with Gazebo?

Welcome to Gazebo!
:::{tip}
To help you navigate our documentation, we have organized it into two primary
paths based on your workflow:

* **Users**: For those who primarily run Gazebo using standard tools (like `gz
sim`), edit SDFormat files, use existing plugins, and interact with running
simulations from the outside — typically by publishing and subscribing to
topics over Gazebo Transport or ROS.
* **Developers**: For those who use individual Gazebo libraries (like
`gz-math`, `sdformat`, or `gz-transport`) directly in their own C++
applications, or those who are developing custom plugins for the simulator
(`gz-sim`) itself.

Regardless of which path fits you best, the first step is to get Gazebo
installed and running. Follow the steps below to set up your environment and
launch a test simulation, and then you can head to the sidebar to find
tutorials tailored to your role.
:::

## Step 1: Install

:::{important}
If you are a [ROS](https://ros.org) user, please first read our tutorial on [ROS/Gazebo installation](ros_installation)
:::

The recommended installation for new users is the use of binary
packages available for the platform to use:

|Platform|Gazebo Versions|
|---|---|
| Ubuntu 26.04 Resolute | [Gazebo Jetty](/docs/jetty/install_ubuntu){.external} (recommended, also if using ROS 2 Lyrical) and [Gazebo Rotary](/docs/rotary/install_ubuntu){.external} (recommended if using ROS 2 Rolling)
| Ubuntu 24.04 Noble | [Gazebo Jetty](/docs/jetty/install_ubuntu){.external} (recommended) and [Gazebo Harmonic](/docs/harmonic/install_ubuntu){.external} (recommended if using ROS 2 Jazzy)
| Ubuntu 22.04 Jammy | [Gazebo Harmonic](/docs/harmonic/install_ubuntu){.external} (recommended) and [Gazebo Fortress](/docs/fortress/install_ubuntu){.external} (recommended if using ROS 2 Humble)
| macOS Sequoia arm64 (until August 2027) | [Gazebo Jetty](/docs/jetty/install_osx){.external} (recommended), [Gazebo Harmonic](/docs/harmonic/install_osx){.external} and [Gazebo Fortress](/docs/fortress/install_osx){.external}
| Windows | Experimental support for [Gazebo Jetty](/docs/jetty/install_windows){.external} via conda-forge and Pixi. There are known runtime issues, [see this issue for details](https://github.com/gazebosim/gz-sim/issues/168).

If the desired platform is not listed above or if a particular feature in a
given [Gazebo release](releases) is needed,
there is an installation package per release available with all the
installation options:

* [Gazebo Jetty (LTS) installation](/docs/jetty/install){.external} options (EOL 2031 May)
* [Gazebo Harmonic (LTS) installation](/docs/harmonic/install){.external} options (EOL 2029 May)
* [Gazebo Fortress (LTS) installation](/docs/fortress/install){.external} options (EOL 2027 May)

If you want to test the latest, unreleased Gazebo changes from `main`, see
the [Rotary release](/docs/rotary/rotary){.external} documentation. Rotary is a
rolling release intended for maintainers and early adopters; new users
should stick to one of the binary releases above.

## Step 2: Run

After installing Gazebo in Step 1, you can launch Gazebo Sim, a 3D robotics
simulator, from a terminal.

* If you are on macOS, see specific instructions in the [macOS section](#macos).

Launch Gazebo by running:

```
gz sim shapes.sdf  # Fortress uses "ign gazebo" instead of "gz sim"
```

This command will launch both the Sim server and Sim GUI with a world
that contains six simple shapes.

Add the `-v 4` command line argument to generate error, warning,
informational, and debugging messages on the console.

```
gz sim shapes.sdf -v 4  # Fortress uses "ign gazebo" instead of "gz sim"
```

Gazebo Sim can also be run headless, i.e. without the GUI, by using the `-s` (server only) flag.

```
gz sim -s shapes.sdf -v 4  # Fortress uses "ign gazebo" instead of "gz sim"
```

Similarly, the GUI can be run independently using the `-g` (gui only) flag.
On start, the GUI will attempt to connect to a server instance.
If a server is not available, then you will see just a blank screen until
a server instances is started.

## Step 3: Create your own world

[SDF](http://sdformat.org/) is used to specify the contents of simulation.
Take a look at the available [SDF tutorials](http://sdformat.org/tutorials)
to get started.

Modifying an existing SDF world is also a good way to get started. Gazebo
Sim ships with a number of [example SDF
worlds](https://github.com/gazebosim/gz-sim/blob/main/examples/worlds)
that you can freely copy and modify. These example SDF files are
installed. Many of the SDF files also have instructions located at the
top of the SDF file. The instructions typically contain information about how to
run Sim with the SDF file in order to experience a particular feature.

There are a wide variety of simulation resources at your disposal on
[https://app.gazebosim.org/fuel](https://app.gazebosim.org/fuel).
If you find a model you'd like to use, then click on the `<>` icon in the
model description page, highlighted in the image below, to copy an SDF
snippet into your clipboard. This snippet can be pasted directly into your
custom SDF file.

![SDF model snippet](images/model_snippet.png)


## Step 4: Explore and learn

This tutorial has covered the basics of getting started with Gazebo.
There are more [versioned tutorials](/docs/latest/tutorials){.external}
covering the basics of the GUI, creating worlds and robots, and more.

Each [Gazebo library](/libs){.external} also has a set of tutorials and
examples. Explore these resources, and don't forget to ask questions and
find solutions at [Robotics Stack Exchange](https://robotics.stackexchange.com/)
(see [Support](support) for other channels).

## macOS

On macOS, you will need to run Gazebo using two terminals, one for the server
and another for the GUI:

```sh
# launch server in one terminal
gz sim -v 4 shapes.sdf -s  # Fortress uses "ign gazebo" instead of "gz sim"
```

```sh
# launch gui in a separate terminal
gz sim -v 4 -g  # Fortress uses "ign gazebo" instead of "gz sim"
```

The GUI on macOS is currently known to be unstable. Basic interaction with
the 3D scene such as camera view control and translation / rotation tools
should be functional. However, some GUI plugins like the Component Inspector
may be buggy and interaction with certain GUI elements may cause the GUI
to crash. Please ticket an issue at https://github.com/gazebosim/gz-sim/
if you run into GUI problems on macOS.

## Citing Gazebo

If you use Gazebo in academic work, please cite the original Gazebo paper:

```bibtex
@inproceedings{koenig2004design,
  title     = {Design and use paradigms for {Gazebo}, an open-source multi-robot simulator},
  author    = {Koenig, Nathan and Howard, Andrew},
  booktitle = {2004 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  volume    = {3},
  pages     = {2149--2154},
  year      = {2004},
  publisher = {IEEE},
  doi       = {10.1109/IROS.2004.1389727}
}
```

The paper is also available on [IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/1389727/).
