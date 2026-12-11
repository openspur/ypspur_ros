^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ypspur_ros
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.8.1 (2026-12-11)
------------------
* Join coordinator thread after it exits (`#150 <https://github.com/openspur/ypspur_ros/issues/150>`_)
* Contributors: nabeya11

0.8.0 (2026-08-03)
------------------
* Add diagnostics error on joint index signal loss (`#147 <https://github.com/openspur/ypspur_ros/issues/147>`_)
* Contributors: nabeya11

0.7.1 (2026-06-24)
------------------
* Add codecov.yml (`#144 <https://github.com/openspur/ypspur_ros/issues/144>`_)
* Initialize publish_odometry_next\_ to fix odometry init timeout (`#142 <https://github.com/openspur/ypspur_ros/issues/142>`_)
* Update required cmake version (`#141 <https://github.com/openspur/ypspur_ros/issues/141>`_)
* Contributors: Atsushi Watanabe, nabeya11

0.7.0 (2025-07-31)
------------------
* Get odometry data by hook (`#135 <https://github.com/openspur/ypspur_ros/issues/135>`_)
* Set tcpNoDelay option to command input topics (`#138 <https://github.com/openspur/ypspur_ros/issues/138>`_)
* Add test for vehicle control (`#137 <https://github.com/openspur/ypspur_ros/issues/137>`_)
* Refactor ypspur_ros to split function (`#136 <https://github.com/openspur/ypspur_ros/issues/136>`_)
* Fix .rosinstall filename for Alpine ROS CI (`#134 <https://github.com/openspur/ypspur_ros/issues/134>`_)
* Migrate to Alpine ROS 1 (`#132 <https://github.com/openspur/ypspur_ros/issues/132>`_)
* Contributors: Atsushi Watanabe

0.6.0 (2024-04-17)
------------------
* Add option to publish digital input data separately (`#128 <https://github.com/openspur/ypspur_ros/issues/128>`_)
* Contributors: Seiga Kiribayashi

0.5.0 (2024-04-02)
------------------
* Add option to stop control on system time jump (`#125 <https://github.com/openspur/ypspur_ros/issues/125>`_)
* Contributors: Atsushi Watanabe

0.4.0 (2024-03-28)
------------------
* Add option to wait convergence of joint trajectory angle and velocity (`#122 <https://github.com/openspur/ypspur_ros/issues/122>`_)
* Use control simulation in yp-spur instead of ypspur_ros (`#120 <https://github.com/openspur/ypspur_ros/issues/120>`_)
* Fix code format (`#121 <https://github.com/openspur/ypspur_ros/issues/121>`_)
* Update assets to v0.6.4 (`#119 <https://github.com/openspur/ypspur_ros/issues/119>`_)
* Update assets to v0.6.3 (`#118 <https://github.com/openspur/ypspur_ros/issues/118>`_)
* Contributors: Atsushi Watanabe, Kazuki Takahashi

0.3.6 (2024-01-10)
------------------
* Avoid publishing joint messages with duplicate stamps (`#115 <https://github.com/openspur/ypspur_ros/issues/115>`_)
* Update assets to v0.6.2 (`#114 <https://github.com/openspur/ypspur_ros/issues/114>`_)
* Update assets to v0.6.1 (`#113 <https://github.com/openspur/ypspur_ros/issues/113>`_)
* Update assets to v0.6.0 (`#112 <https://github.com/openspur/ypspur_ros/issues/112>`_)
* Update assets to v0.5.2 (`#111 <https://github.com/openspur/ypspur_ros/issues/111>`_)
* Update assets to v0.5.1 (`#110 <https://github.com/openspur/ypspur_ros/issues/110>`_)
* Update assets to v0.5.0 (`#109 <https://github.com/openspur/ypspur_ros/issues/109>`_)
* Update assets to v0.4.2 (`#108 <https://github.com/openspur/ypspur_ros/issues/108>`_)
* Update assets to v0.4.1 (`#107 <https://github.com/openspur/ypspur_ros/issues/107>`_)
* Update assets to v0.4.0 (`#106 <https://github.com/openspur/ypspur_ros/issues/106>`_)
* Update assets to v0.3.4 (`#102 <https://github.com/openspur/ypspur_ros/issues/102>`_)
* Update assets to v0.3.3 (`#101 <https://github.com/openspur/ypspur_ros/issues/101>`_)
* Update assets to v0.3.2 (`#100 <https://github.com/openspur/ypspur_ros/issues/100>`_)
* Contributors: Atsushi Watanabe, Mark Hedley Jones

0.3.5 (2021-06-16)
------------------
* Avoid publishing duplicated odometry (`#97 <https://github.com/openspur/ypspur_ros/issues/97>`_)
* Update assets to v0.3.1 (`#96 <https://github.com/openspur/ypspur_ros/issues/96>`_)
* Update assets to v0.3.0 (`#95 <https://github.com/openspur/ypspur_ros/issues/95>`_)
* Update assets to v0.2.0 (`#94 <https://github.com/openspur/ypspur_ros/issues/94>`_)
* Migrate to tf2 (`#93 <https://github.com/openspur/ypspur_ros/issues/93>`_)
* Update assets to v0.1.5 (`#92 <https://github.com/openspur/ypspur_ros/issues/92>`_)
* Add LICENSE file (`#91 <https://github.com/openspur/ypspur_ros/issues/91>`_)
* Contributors: Atsushi Watanabe, Naotaka Hatao, f-fl0

0.3.4 (2020-12-23)
------------------

0.3.3 (2020-12-23)
------------------
* Update assets to v0.1.4 (`#86 <https://github.com/openspur/ypspur_ros/issues/86>`_)
* Contributors: Atsushi Watanabe

0.3.2 (2020-12-23)
------------------
* Update ypspur version (`#83 <https://github.com/openspur/ypspur_ros/issues/83>`_)
* Update assets to v0.1.3 (`#82 <https://github.com/openspur/ypspur_ros/issues/82>`_)
* Update assets to v0.1.2 (`#81 <https://github.com/openspur/ypspur_ros/issues/81>`_)
* Migrate to GitHub Actions (`#79 <https://github.com/openspur/ypspur_ros/issues/79>`_)
* Update assets to v0.0.10 (`#78 <https://github.com/openspur/ypspur_ros/issues/78>`_)
* Update assets to v0.0.9 (`#76 <https://github.com/openspur/ypspur_ros/issues/76>`_)
* Update CI scripts (`#77 <https://github.com/openspur/ypspur_ros/issues/77>`_)
* Update cmake version of cmake_minimum_required() from 2.8.3 to 3.0.2 (`#75 <https://github.com/openspur/ypspur_ros/issues/75>`_)
* Update assets to v0.0.8 (`#72 <https://github.com/openspur/ypspur_ros/issues/72>`_)
* Add Noetic CI job and pre-release test jobs (`#69 <https://github.com/openspur/ypspur_ros/issues/69>`_)
* Update assets to v0.0.7 (`#68 <https://github.com/openspur/ypspur_ros/issues/68>`_)
* Update assets to v0.0.6 (`#67 <https://github.com/openspur/ypspur_ros/issues/67>`_)
* Contributors: Atsushi Watanabe, Kazuki Takahashi, Seiga Kiribayashi

0.3.1 (2019-12-16)
------------------
* Fix communication error handling (`#64 <https://github.com/openspur/ypspur_ros/issues/64>`_)
* Drop support for yp-spur<1.17.0 to simplify the code (`#63 <https://github.com/openspur/ypspur_ros/issues/63>`_)
* Add sleep to ensure publishing rosout before exit (`#61 <https://github.com/openspur/ypspur_ros/issues/61>`_)
* Fix coding style (`#62 <https://github.com/openspur/ypspur_ros/issues/62>`_)
* Add post-release test script (`#58 <https://github.com/openspur/ypspur_ros/issues/58>`_)
* Disable CI build on indigo (`#59 <https://github.com/openspur/ypspur_ros/issues/59>`_)
* Contributors: Atsushi Watanabe

0.3.0 (2019-05-09)
------------------
* Add parameter to set expire duration of cmd_vel (`#55 <https://github.com/openspur/ypspur_ros/issues/55>`_)
* Ignore outdated JointTrajectory command (`#54 <https://github.com/openspur/ypspur_ros/issues/54>`_)
* Fix exception type (`#52 <https://github.com/openspur/ypspur_ros/issues/52>`_)
* Fix subprocess handling (`#48 <https://github.com/openspur/ypspur_ros/issues/48>`_)
* Add device error status diagnostic output (`#46 <https://github.com/openspur/ypspur_ros/issues/46>`_)
* Fix test dependencies and update manifest (`#42 <https://github.com/openspur/ypspur_ros/issues/42>`_)
* Contributors: Atsushi Watanabe

0.2.0 (2018-06-07)
------------------
* Add CI build for melodic (`#37 <https://github.com/openspur/ypspur_ros/issues/37>`_)

  * Also rename ci script directory

* Add encrypted token for image caching (`#35 <https://github.com/openspur/ypspur_ros/issues/35>`_)
* Migrate to ROS recommended namespace model (`#31 <https://github.com/openspur/ypspur_ros/issues/31>`_)
* Fix --enable-get-digital-io arg to ypspur-coordinator (`#33 <https://github.com/openspur/ypspur_ros/issues/33>`_)
* Fix installation of nodes (`#30 <https://github.com/openspur/ypspur_ros/issues/30>`_)
* Fix variable and class naming styles (`#29 <https://github.com/openspur/ypspur_ros/issues/29>`_)
* Contributors: Atsushi Watanabe

0.1.0 (2018-04-19)
------------------
* Update CI settings (`#25 <https://github.com/openspur/ypspur_ros/issues/25>`_)

  * Use docker hub as a cache

* Fix build dependencies (`#24 <https://github.com/openspur/ypspur_ros/issues/24>`_)

  * Fix cmake target build deps
  * Fix package deps

* Fix joint state timestamp coherency (`#23 <https://github.com/openspur/ypspur_ros/issues/23>`_)

  * Fix joint state timestamp coherency
  * Use system time if yp-spur didn't provide stamp

* Add build test on indigo. (`#20 <https://github.com/openspur/ypspur_ros/issues/20>`_)
* Fix coding style. (`#19 <https://github.com/openspur/ypspur_ros/issues/19>`_)
* Fix timestamp in simulation mode. (`#18 <https://github.com/openspur/ypspur_ros/issues/18>`_)
* Add build test. (`#17 <https://github.com/openspur/ypspur_ros/issues/17>`_)

  * Add build test.
  * Fix indent in CMakeFile.
  * Fix package deps.

* Support running ypspur-coordinator by using PATH env. (`#14 <https://github.com/openspur/ypspur_ros/issues/14>`_)
* Use find_package(ypspur) instead of catkin_package. (`#12 <https://github.com/openspur/ypspur_ros/issues/12>`_)
* Use CMake version of ypspur. (`#10 <https://github.com/openspur/ypspur_ros/issues/10>`_)

  * Also, fix dummy dependency to system_lib.

* adds README (`#9 <https://github.com/openspur/ypspur_ros/issues/9>`_)
* publishes digital input port state (`#8 <https://github.com/openspur/ypspur_ros/issues/8>`_)
* fixes to compile with old versions of YP-Spur which does not have joint_ang_vel command
* adds error handling on joint trajectory control
* joint_position_to_joint_trajectory: temporary removes time to accelerate
* joint_position_to_joint_trajectory: skips duplicated joint command
* joint_position_to_joint_trajectory: takes care of the current joint position
* adds joint_position_to_joint_trajectory converter
* fixes uncleared joint trajectory command cache
* increases cmd_joint input buffer
* allows divided joint trajectory command
* adds joint trajectory control
* fixes DIO default status parameter setting
* supports joint effort output (`#4 <https://github.com/openspur/ypspur_ros/issues/4>`_)

  * This also fixes a bug that joint effort field was filled by velocity value on the version of YP-Spur without joint control support.
  
* changes default vel/acc settings to use values defined in the parameter file
* fixes ypspur-coordinator process monitoring
* adds vehicle control mode interface
* fixes digital IO control
* adds param to set tf timestamp offset
* adds simple simulation of robot control and joint angle control
* adds ros::shutdown before quiting the main loop
* fixes A/D output message type
* joint_tf_publisher: adds node to generate tf messages from joint topic
* adds combined joint position control input
* adds parameters to specify A/D port name in the output message
* adds digital I/O port output
* changes A/D related parameter names (ad_enable0 to ad0_enable)
* changes names of the joint control inputs according to the specified joint names
* supports more than two joint control
* adds retry and error handling in getID script
* improves ypspur-coordinator availability check
* ROS interface of the mobile robot control platform "YP-Spur"
* Contributors: Atsushi Watanabe
