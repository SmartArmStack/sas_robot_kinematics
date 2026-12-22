FROM murilomarinho/sas:jazzy
LABEL authors="murilomarinho"
SHELL ["/bin/bash", "-c"]
ENV BASH_ENV="/etc/bash_env"

RUN sudo apt-get update && sudo apt-get upgrade --with-new-pkgs -y
RUN python3 -m pip install --upgrade dqrobotics --break-system-packages
RUN sudo sudo apt-get remove -y ros-jazzy-sas-robot-kinematics
RUN mkdir -p /root/sas_robot_kinematics_devel/src/
COPY . /root/sas_robot_kinematics_devel/src/sas_robot_kinematics