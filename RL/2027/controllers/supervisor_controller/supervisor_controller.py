"""Supervisor Webots CoVAPSy : resets fiables aux pas physiques 8/16/32 ms.

Protocoles :
  RESET:<id> -> RESET_OK:<id>
  POSE:x:y toutes les 64 ms simulees
  STATUS:ROLLED toutes les 64 ms si voiture fortement renversee

Les retransmissions de RESET avec un identifiant identique ne doivent
JAMAIS produire plusieurs teleportations.
"""

import math
import random

from controller import Supervisor


NB_SPARRINGPARTNER_CARS = 0
RECEIVER_PERIOD_MS = 32
TELEMETRY_PERIOD_MS = 64
ROLLOVER_UP_Z_THRESHOLD = 0.5  # axe Z local vs verticale mondiale, ~60 deg
PI = math.pi

# Poses de depart du simulateur Eduscol train_track_2023.wbt.
STARTING_POSITIONS = [
    [[0.00, 4.00], [5.10, 5.30], 0.00],
    [[4.95, 5.15], [0.30, 4.00], -PI / 2],
    [[2.70, 4.50], [-1.25, -0.75], PI],
    [[3.20, 3.45], [2.00, 2.40], PI / 2],
    [[1.90, 2.70], [3.10, 3.30], PI],
    [[0.00, 0.25], [-0.50, 1.50], -PI / 2],
    [[-2.20, -1.90], [-0.50, 2.30], PI / 2],
]


def random_pose(zone, reversed_direction):
    x = random.uniform(*zone[0])
    y = random.uniform(*zone[1])
    yaw = random.uniform(zone[2] - PI / 12, zone[2] + PI / 12)
    if reversed_direction:
        yaw += PI
    yaw = (yaw + PI) % (2 * PI) - PI
    return [x, y, 0.039], [0.0, 0.0, 1.0, yaw]


def lookup(supervisor, name):
    node = supervisor.getFromDef(name)
    if node is None:
        raise RuntimeError(f"Noeud DEF {name} introuvable dans le monde")
    return node


def place(node, position, rotation):
    node.getField("translation").setSFVec3f(position)
    node.getField("rotation").setSFRotation(rotation)
    node.setVelocity([0.0] * 6)
    # Reset de l'inertie, y compris les solides descendants :
    # ne pas conserver l'elan de la collision precedente.
    node.resetPhysics()


def is_rolled(car):
    # Dans ce monde z-up, getOrientation()[8] vaut le produit scalaire
    # de l'axe Z de la voiture avec la verticale du monde.
    rot = car.getOrientation()
    return rot[8] < ROLLOVER_UP_Z_THRESHOLD


def main():
    supervisor = Supervisor()
    timestep = int(supervisor.getBasicTimeStep())
    if (timestep <= 0 or RECEIVER_PERIOD_MS % timestep
            or TELEMETRY_PERIOD_MS % timestep):
        raise ValueError(
            f"basicTimeStep={timestep} ms incompatible avec "
            f"receiver={RECEIVER_PERIOD_MS} ms / telemetrie={TELEMETRY_PERIOD_MS} ms"
        )

    receiver = supervisor.getDevice("receiver")
    receiver.enable(RECEIVER_PERIOD_MS)
    emitter = supervisor.getDevice("emitter")
    car = lookup(supervisor, "TT02_2023b_RL")
    companions = [
        lookup(supervisor, f"sparringpartner_car_{i}")
        for i in range(NB_SPARRINGPARTNER_CARS)
    ]

    last_request_id = None
    last_telemetry_s = -TELEMETRY_PERIOD_MS / 1000.0
    print(f"[SUPERVISOR] Pret, physique {timestep} ms, "
          f"{len(companions)} compagnons")

    while supervisor.step(timestep) != -1:
        now = supervisor.getTime()
        if now - last_telemetry_s >= TELEMETRY_PERIOD_MS / 1000.0 - 1e-9:
            x, y, _ = car.getPosition()
            emitter.send(f"POSE:{x:.5f}:{y:.5f}")
            if is_rolled(car):
                emitter.send("STATUS:ROLLED")
            last_telemetry_s = now

        while receiver.getQueueLength() > 0:
            msg = receiver.getString()
            receiver.nextPacket()
            if not msg.startswith("RESET:"):
                continue

            request_id = msg.split(":", 1)[1]
            if request_id == last_request_id:
                # Un ACK perdu ne doit pas engendrer un deuxieme reset.
                emitter.send(f"RESET_OK:{request_id}")
                continue

            last_request_id = request_id
            reversed_direction = random.choice([False, True])
            zones = random.sample(STARTING_POSITIONS, 1 + len(companions))
            position, rotation = random_pose(zones[0], reversed_direction)
            place(car, position, rotation)
            for companion, zone in zip(companions, zones[1:]):
                pos, rot = random_pose(zone, reversed_direction)
                place(companion, pos, rot)

            # Laisser Webots appliquer les poses et le reset de physique
            # avant de confirmer l'operation au RL.
            if supervisor.step(timestep) == -1:
                return
            emitter.send(f"RESET_OK:{request_id}")
            print(f"[SUPERVISOR] RESET_OK:{request_id} "
                  f"| RL x={position[0]:.2f} y={position[1]:.2f} "
                  f"yaw={rotation[3]:.2f}")


if __name__ == "__main__":
    main()
