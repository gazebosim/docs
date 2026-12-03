# Gazebo Releases

This page details the set of past and planned releases.

## What is a Release?

A release of Gazebo consists of a set of versioned [Gazebo Libraries](/libs){.external}. Each library follows [semantic versioning](https://semver.org){.external}, and the major version of a library is guaranteed not to change with an Gazebo release. This essentially means you can develop code against a release of Gazebo without the worry of breaking changes being made upstream.

### Naming Scheme

A Gazebo release follows the form "Gazebo Codename", for example Gazebo Acropolis. The codename is alphabetically increasing, and chosen to fall loosely within the architectural domain.

## Rolling releases

Separate from the dated codename releases listed below, Gazebo also
publishes a rolling release stream called **Rotary**, built continuously
from the `main` branches of every Gazebo library every night.
Rotary is not tied to codename or major version and is intended for
maintainers, CI systems, and early adopters.
See the [Rotary release](https://gazebosim.org/docs/rotary/rotary) page for details and
installation instructions.

## Release List

| Name                                                     | Date      | EOL date  | Notes        |
|----------------------------------------------------------|-----------|-----------|--------------|
| [Rotary](https://gazebosim.org/docs/rotary)              | Rolling   | —         | Experimental |
| M                                                        | Mar, 2027 | Dec, 2028 |       |
| [Jetty](https://gazebosim.org/docs/jetty)                | Sep, 2025 | May, 2031 | Long-term support (LTS) |
| [Ionic](https://gazebosim.org/docs/ionic)                | Sep, 2024 | Dec, 2026 | End of life (EOL) |
| [Harmonic](https://gazebosim.org/docs/harmonic)          | Sep, 2023 | May, 2029 | Long-term support (LTS) |
| [Garden](https://gazebosim.org/docs/garden)              | Sep, 2022 | Nov, 2024 | End of life (EOL)       |
| [Fortress](https://gazebosim.org/docs/fortress)          | Sep, 2021 | May, 2027 | Long-term support (LTS) |
| [Edifice](https://gazebosim.org/docs/edifice)            | Mar, 2021 | Mar, 2022 | End of life (EOL)       |
| [Dome](https://gazebosim.org/docs/dome)                  | Sep, 2020 | Dec, 2021 | End of life (EOL)       |
| [Citadel](https://gazebosim.org/docs/citadel)            | Dec, 2019 | Dec, 2024 | End of life (EOL)       |
| [Blueprint](https://gazebosim.org/docs/blueprint)        | May, 2019 | Dec, 2020 | End of life (EOL)       |
| [Acropolis](https://gazebosim.org/docs/acropolis)        | Feb, 2019 | Sep, 2019 | End of life (EOL)       |

~~~mermaid
gantt
    title Gazebo release support dates
    axisFormat %Y
    dateFormat  YYYY-MM
                          
    M                  :gz_m,      2027-03, 2028-12
    Jetty       :crit, :jetty,     2025-09, 2031-05
    Ionic              :ionic,     2024-09, 2026-12
    Harmonic    :crit, :harmonic,  2023-09, 2029-05
    Garden             :garden,    2022-09, 2024-11
    Fortress    :crit, :fortress,  2021-09, 2027-05
    Edifice            :edifice,   2021-03, 1y
    Dome               :dome,      2020-09, 2021-12
    Citadel            :citadel,   2019-12, 5y
    Blueprint          :blueprint, 2019-05, 2020-12
    Acropolis          :acropolis, 2019-02, 2019-09
~~~

## Library Versions

Gazebo adheres to [semantic versioning](https://semver.org), with the
addition that ABI is considered part of the public interface. In summary:

* **Major** version increased when incompatible ABI/API changes are made.
* **Minor** version increased when functionality has been added in a
  backwards-compatible manner, but it may not be forward-compatible. That is,
  code compiled against minor `N` will work with minor `N+1`, but code compiled
  against minor `N+1` may not work with minor `N`.
* **Patch** version increased when backwards-compatible bug fixes are released.
* **Pre-release** version used before making stable releases, using the `~`
  separator.

### Deprecation strategy

Where possible, a tick-tock deprecation strategy is used during major version
increments. Deprecated code produces compile-time or runtime warnings (tick).
These warnings serve as notification to users that their code should be upgraded.
The next major release removes the deprecated functionality (tock).

Example of function `foo` deprecated and replaced by function `bar`:

Version     | API
----------- | ---
gz-(N)     | void foo();
gz-(N+1)   | void foo() GZ_DEPRECATED(N+1); <br> void bar();
gz-(N+2)   | void bar();

### Support lifecycle

Check out [this table](https://github.com/gazebosim/docs/blob/master/tools/versions.md)
for a list of release and EOL dates for all versions of all libraries.

### Supported platforms

Platforms are defined as a combination of operating system and architecture.
For example, "Ubuntu Noble on amd64".

Each release is targeted at a specific set of platforms. A support level applies
to an entire Gazebo release, including all library versions within it. The
supported platforms for each release are listed on their home pages (i.e.
[Harmonic](https://gazebosim.org/docs/harmonic)).

In general, there are three categories of support for a platform:

* **Official support**: Officially supported platforms are regularly tested on
  continuous integration and released as binary packages. Errors or bugs
  discovered in these platforms are prioritized for correction by the
  development team. Significant errors discovered in these platforms can impact
  release dates and we strive to resolve all known high priority errors in
  officially supported platforms prior to new version releases.
* **Best-effort support**: Platforms supported at best-effort may be regularly
  tested on continuous integration and / or released as binary packages. Errors
  may be present in released versions for these platforms. Known errors in
  best-effort platforms will be addressed subject to resource availability on a
  best-effort basis and may or may not be corrected prior to new releases.
* **No effort to support**: All platforms not included under official or
  best-effort support are considered not supported. If a release is functional
  in a platform that isn't supported at a point in time, there are no guarantees
  that it will remain so in the future. Pull requests addressing issues on these
  platforms may be considered if they don't break any supported platforms and
  reviewed as time allows.

If you or your company are interested in directly supporting, or
sponsoring the support of other platforms, please contact
`info@openrobotics.org`.

