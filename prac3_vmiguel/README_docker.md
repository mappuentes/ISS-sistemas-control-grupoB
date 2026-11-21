# Docker

    docker compose up --build
    docker compose run --rm ga ros2 topic echo /ga/result
    docker compose run --rm ga ros2 topic pub --once /ga/run ga_interfaces/msg/GaConfig "{generations: 20}"
    docker compose down

Docker Hub:

    docker login
    export DOCKERHUB_USER=tu_usuario TAG=1.0
    docker compose build
    docker compose push simulator

Otra máquina:

    export DOCKERHUB_USER=tu_usuario TAG=1.0
    docker compose pull
    docker compose up --no-build
