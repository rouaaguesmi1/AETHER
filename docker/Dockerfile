# AETHER development and simulation image: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.
FROM ubuntu:24.04

COPY scripts/install_dependencies.sh /tmp/install_dependencies.sh
RUN bash /tmp/install_dependencies.sh \
    && rm -rf /var/lib/apt/lists/* /tmp/install_dependencies.sh

# PYTHONDONTWRITEBYTECODE keeps __pycache__ out of the bind-mounted sources.
ENV LANG=en_US.UTF-8 \
    PYTHONDONTWRITEBYTECODE=1 \
    RCUTILS_COLORIZED_OUTPUT=1

COPY docker/entrypoint.sh /usr/local/bin/aether-entrypoint
RUN chmod +x /usr/local/bin/aether-entrypoint

WORKDIR /aether/aether_ws
ENTRYPOINT ["aether-entrypoint"]
CMD ["bash"]
