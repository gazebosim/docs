# Gazebo Ionic

Gazebo Ionic was the 9th major release of Gazebo. It was a
short-term release.

:::{warning}
Ionic has reached end-of-life on December 2026. This page exists for archival purposes.
Please refer to the latest supported version.
:::

## Binary installation instructions

Binary installation is the recommended method of installing Gazebo.

 * [Binary Installation on Ubuntu](install_ubuntu)
 * [Binary Installation on macOS](install_osx)
 * [Binary Installation on Windows](install_windows)

## Source Installation instructions

Source installation is recommended for users planning on altering Gazebo's source code (advanced).

 * [Source Installation on Ubuntu](install_ubuntu_src)
 * [Source Installation on macOS](install_osx_src)
 * [Source Installation on Windows](install_windows_src)

## Building documentation

After completing a source installation, you can build the documentation for
the Gazebo libraries from the root of the workspace.

Install Doxygen and the documentation dependencies. On Ubuntu:

```bash
sudo apt-get install -y doxygen graphviz
```

**Note:** Building documentation for `sdformat` requires the additional
`texlive-latex-extra` package. Install the documentation dependencies with:

```bash
sudo apt-get install -y doxygen graphviz texlive-latex-extra
```

Then run:

```bash
colcon build --merge-install \
  --cmake-args -DBUILD_TESTING=OFF \
  --cmake-target doc
```

The generated documentation for each library can be found under:

```text
build/<package>/doxygen/html/
```

## Ionic Libraries

The Ionic collection is composed of many different Gazebo libraries. The
collection assures that all libraries are compatible and can be used together.

| Library name       | Version       |
| ------------------ |:-------------:|
|   gz-cmake         |       4.x     |
|   gz-common        |       6.x     |
|   gz-fuel-tools    |       10.x     |
|   gz-sim           |       9.x     |
|   gz-gui           |       9.x     |
|   gz-launch        |       8.x     |
|   gz-math          |       8.x     |
|   gz-msgs          |      11.x     |
|   gz-physics       |       8.x     |
|   gz-plugin        |       3.x     |
|   gz-rendering     |       9.x     |
|   gz-sensors       |       9.x     |
|   gz-tools         |       2.x     |
|   gz-transport     |      14.x     |
|   gz-utils         |       3.x     |
|   sdformat         |      15.x     |

## Supported platforms

Ionic is [supported](releases) on the platforms below.

These are the **officially** supported platforms:

* Ubuntu Noble on amd64

Platforms supported at **best-effort** include arm architectures, Windows and
macOS. See
[this ticket](https://github.com/gazebo-tooling/release-tools/issues/1158)
for the full status.
