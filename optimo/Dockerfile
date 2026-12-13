FROM ros:humble-ros-base
SHELL ["/bin/bash", "-c"]

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-numpy \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
COPY src/ src/

RUN apt-get update \
 && rosdep install --from-paths src --ignore-src -y -r \
 && rm -rf /var/lib/apt/lists/* \
 && source /opt/ros/humble/setup.bash \
 && colcon build

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
 && echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc

COPY ros_entrypoint_ws.sh /ros_entrypoint_ws.sh
RUN chmod +x /ros_entrypoint_ws.sh
ENTRYPOINT ["/ros_entrypoint_ws.sh"]
CMD ["bash"]
