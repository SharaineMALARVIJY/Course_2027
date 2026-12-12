"""Entrainement PPO de la TT02 avec Webots (sans ROS 2).

Compatible avec le Supervisor associe :
  RESET:<session>-<numero> -> RESET_OK:<session>-<numero>
  POSE:x:y (telemetrie periodique)
  STATUS:ROLLED (voiture renversee)

Le basicTimeStep controle la physique (8/16/32 ms), tandis que PPO prend
une decision toutes les ACTION_PERIOD_MS = 32 ms simulees.

L'observation est inchangee : LiDAR brut indices 80..280 (201 mesures),
LiDAR precedent, vitesse commandee et braquage commande.
"""

import argparse
import math
import uuid
from collections import deque

import gymnasium as gym
import numpy as np
from stable_baselines3 import PPO
from vehicle import Driver


# Commande : conserver les valeurs de la version fonctionnelle a 32 ms.
ACTION_PERIOD_MS = 32
FRONT_START = 80
FRONT_STOP = 281
FRONT_RAYS = FRONT_STOP - FRONT_START
LIDAR_MAX_M = 12.0
MIN_VALID_RAYS = 20
MAX_SPEED_M_S = 12.0 / 3.6
MAX_STEERING_RAD = 0.28
SPEED_STEP_M_S = 0.05             # variation maxi par decision PPO (32 ms)
STEERING_STEP_RAD = math.radians(9.0)

# Fin d'episode et protocole de reset.
COLLISION_M = 0.17
COLLISION_REWARD = -500.0
MAX_EPISODE_STEPS = 16_384        # pas PPO (et NON pas physiques)
STUCK_GRACE_S = 1.5
STUCK_DURATION_S = 1.5
STUCK_COMMAND_KMH = 1.5
STUCK_SPEED_KMH = 0.2
STUCK_MIN_MOVEMENT_M = 0.05
RESET_MAX_ATTEMPTS = 5
RESET_REPLY_TIMEOUT_S = 8.0
RESET_RETRANSMIT_S = 0.5
SENSOR_STABILIZATION_S = 0.30


class WebotsGymEnvironment(Driver, gym.Env):
    def __init__(self):
        Driver.__init__(self)
        gym.Env.__init__(self)

        self.basic_step_ms = int(self.getBasicTimeStep())
        if self.basic_step_ms <= 0 or ACTION_PERIOD_MS % self.basic_step_ms:
            raise ValueError(
                f"basicTimeStep={self.basic_step_ms} ms : il doit diviser "
                f"{ACTION_PERIOD_MS} ms (par ex. 8, 16 ou 32 ms)"
            )
        self.basic_step_s = self.basic_step_ms / 1000.0
        self.action_steps = ACTION_PERIOD_MS // self.basic_step_ms

        self.lidar = self.getDevice("RpLidarA2")
        self.lidar.enable(self.basic_step_ms)
        if self.lidar.getHorizontalResolution() != 360:
            raise RuntimeError("Le LiDAR doit fournir 360 rayons bruts")

        self.receiver = self.getDevice("receiver")
        self.receiver.enable(self.basic_step_ms)
        self.emitter = self.getDevice("emitter")

        self.action_space = gym.spaces.Box(
            low=-1.0, high=1.0, shape=(2,), dtype=np.float32
        )
        self.observation_space = gym.spaces.Dict({
            "current_lidar": gym.spaces.Box(0.0, 1.0, (FRONT_RAYS,), dtype=np.float32),
            "previous_lidar": gym.spaces.Box(0.0, 1.0, (FRONT_RAYS,), dtype=np.float32),
            "previous_speed": gym.spaces.Box(0.0, 1.0, (1,), dtype=np.float32),
            "previous_angle": gym.spaces.Box(-1.0, 1.0, (1,), dtype=np.float32),
        })

        self.speed_m_s = 0.0
        self.steering_rad = 0.0
        self.previous_lidar = np.zeros(FRONT_RAYS, dtype=np.float32)
        self.episode_steps = 0
        self.episode_number = 0
        self.episode_start_s = 0.0
        self.slow_since_s = None
        self.rolled = False
        self.pose_history = deque(maxlen=128)
        self.session_id = uuid.uuid4().hex[:10]
        self.reset_counter = 0
        self._set_motion(0.0, 0.0)

        print(
            f"[INIT] physique={self.basic_step_ms} ms, "
            f"decision PPO={ACTION_PERIOD_MS} ms "
            f"({self.action_steps} pas physiques/decision), "
            f"LiDAR brut={FRONT_START}..{FRONT_STOP - 1}"
        )

    def _tick(self):
        """Un pas physique Webots (pas une transition PPO)."""
        if Driver.step(self) == -1:
            raise RuntimeError("Webots a arrete la simulation")

    def _set_motion(self, speed_m_s, steering_rad):
        self.speed_m_s = float(np.clip(speed_m_s, 0.0, MAX_SPEED_M_S))
        self.steering_rad = float(np.clip(
            steering_rad, -MAX_STEERING_RAD, MAX_STEERING_RAD
        ))
        self.setCruisingSpeed(self.speed_m_s * 3.6)  # km/h
        self.setSteeringAngle(self.steering_rad)     # rad

    def _lidar_front(self):
        raw = np.asarray(self.lidar.getRangeImage(), dtype=np.float64)
        if raw.shape != (360,):
            raise RuntimeError(f"Image LiDAR inattendue : {raw.shape}")

        front = raw[FRONT_START:FRONT_STOP].copy()
        valid = np.isfinite(front) & (front > 0.0) & (front < LIDAR_MAX_M)
        front[~valid] = 0.0  # conserver le traitement de la version validee
        closest = front[front > 0.0]
        nearest_m = float(closest.min()) if closest.size else None
        normalized = (front / LIDAR_MAX_M).astype(np.float32)
        return normalized, nearest_m, int(valid.sum())

    def _build_observation(self, current, initial=False):
        obs = {
            "current_lidar": current.copy(),
            "previous_lidar": current.copy() if initial else self.previous_lidar.copy(),
            "previous_speed": np.array([
                0.0 if initial else self.speed_m_s / MAX_SPEED_M_S
            ], dtype=np.float32),
            "previous_angle": np.array([
                0.0 if initial else self.steering_rad / MAX_STEERING_RAD
            ], dtype=np.float32),
        }
        self.previous_lidar = current.copy()
        return obs

    def _consume_telemetry(self):
        """La telemetrie ne sert pas d'observation au reseau PPO."""
        while self.receiver.getQueueLength() > 0:
            msg = self.receiver.getString()
            self.receiver.nextPacket()
            if msg.startswith("POSE:"):
                try:
                    _, x, y = msg.split(":", 2)
                    self.pose_history.append((self.getTime(), float(x), float(y)))
                except ValueError:
                    pass
            elif msg == "STATUS:ROLLED":
                self.rolled = True

    def _position_stuck(self):
        now = self.getTime()
        while self.pose_history and now - self.pose_history[0][0] > STUCK_DURATION_S:
            self.pose_history.popleft()
        if len(self.pose_history) < 2:
            return False
        first, last = self.pose_history[0], self.pose_history[-1]
        if now - last[0] > 0.25:  # ne pas conclure avec une telemetrie trop ancienne
            return False
        if last[0] - first[0] < STUCK_DURATION_S * 0.8:
            return False
        return math.hypot(last[1] - first[1], last[2] - first[2]) < STUCK_MIN_MOVEMENT_M

    def _request_reset(self):
        # Vider les anciens messages (anciens POSE, STATUS ou ACK).
        while self.receiver.getQueueLength() > 0:
            self.receiver.nextPacket()

        self.reset_counter += 1
        request_id = f"{self.session_id}-{self.reset_counter}"
        request = f"RESET:{request_id}"
        expected = f"RESET_OK:{request_id}"

        deadline = self.getTime() + RESET_REPLY_TIMEOUT_S
        next_send_at = self.getTime()
        while self.getTime() < deadline:
            if self.getTime() >= next_send_at:
                # Les repetitions du meme identifiant sont dedupliquees
                # par le Supervisor : une seule teleportation.
                self.emitter.send(request)
                next_send_at = self.getTime() + RESET_RETRANSMIT_S

            self._tick()
            while self.receiver.getQueueLength() > 0:
                msg = self.receiver.getString()
                self.receiver.nextPacket()
                if msg == expected:
                    return

        raise RuntimeError(f"Supervisor : pas de reponse a {request} en "
                           f"{RESET_REPLY_TIMEOUT_S:.1f} s simulees")

    def reset(self, *, seed=None, options=None):
        gym.Env.reset(self, seed=seed)
        self._set_motion(0.0, 0.0)
        self.episode_steps = 0
        self.slow_since_s = None
        self.rolled = False
        self.pose_history.clear()

        for attempt in range(1, RESET_MAX_ATTEMPTS + 1):
            self._request_reset()
            self._set_motion(0.0, 0.0)
            self.pose_history.clear()
            self.rolled = False

            # Duree en secondes simulees, independante du basicTimeStep.
            for _ in range(math.ceil(SENSOR_STABILIZATION_S / self.basic_step_s)):
                self._tick()
                self._consume_telemetry()

            current, nearest, valid_count = self._lidar_front()
            if (valid_count >= MIN_VALID_RAYS
                    and nearest is not None and nearest >= COLLISION_M
                    and not self.rolled):
                self.episode_number += 1
                self.episode_start_s = self.getTime()
                self.slow_since_s = None
                obs = self._build_observation(current, initial=True)
                return obs, {}

            print(f"[RESET] depart invalide, tentative {attempt}/{RESET_MAX_ATTEMPTS} "
                  f"(min={nearest} m, rayons={valid_count}, rolled={self.rolled})")

        raise RuntimeError("Aucun depart valide apres plusieurs resets : "
                           "verifier les poses et le LiDAR")

    def step(self, action):
        action = np.asarray(action, dtype=np.float32).reshape(2)
        speed = max(0.1, self.speed_m_s + float(np.clip(action[0], -1, 1)) * SPEED_STEP_M_S)
        steer = self.steering_rad + float(np.clip(action[1], -1, 1)) * STEERING_STEP_RAD
        self._set_motion(speed, steer)

        # Une seule action PPO, maintenue pendant 32 ms simulees.
        # Surveiller la proximite / le retournement a CHAQUE sous-pas physique,
        # pour interrompre rapidement l'action si besoin.
        nearest_m, valid_count = None, 0
        current = None
        reason = None
        for _ in range(self.action_steps):
            self._tick()
            self._consume_telemetry()
            current, nearest_m, valid_count = self._lidar_front()
            if self.rolled:
                reason = "retournement"
            elif valid_count < MIN_VALID_RAYS:
                reason = "lidar_invalide"
            elif nearest_m is not None and nearest_m < COLLISION_M:
                reason = "mur_proche"
            if reason:
                # Sortir avant le prochain sous-pas physique. La commande
                # reste accessible a l'observation terminale, puis est
                # annulee plus bas a la fin de l'episode.
                break

        # Compteur = transitions PPO (et non pas physiques).
        self.episode_steps += 1
        obs = self._build_observation(current)
        commanded_kmh = self.speed_m_s * 3.6
        measured_kmh = abs(float(self.getCurrentSpeed()))
        now = self.getTime()
        elapsed = now - self.episode_start_s

        if (elapsed >= STUCK_GRACE_S
                and commanded_kmh >= STUCK_COMMAND_KMH
                and measured_kmh <= STUCK_SPEED_KMH):
            if self.slow_since_s is None:
                self.slow_since_s = now
        else:
            self.slow_since_s = None

        if reason is None:
            if (elapsed >= STUCK_GRACE_S + STUCK_DURATION_S
                    and commanded_kmh >= STUCK_COMMAND_KMH
                    and self._position_stuck()):
                reason = "aucun_deplacement"
            elif (self.slow_since_s is not None
                  and now - self.slow_since_s >= STUCK_DURATION_S):
                reason = "voiture_bloquee"
            elif measured_kmh > 30.0:
                reason = "vitesse_anormale"

        terminated = reason is not None
        truncated = not terminated and self.episode_steps >= MAX_EPISODE_STEPS
        if terminated:
            reward = COLLISION_REWARD
            self._set_motion(0.0, 0.0)
            print(f"[EPISODE {self.episode_number}] {reason} "
                  f"| PPO_steps={self.episode_steps} | temps={elapsed:.2f} s")
        else:
            # Recompense existante (pas de changement de fonction de recompense).
            proximity = (nearest_m if nearest_m is not None else 0.0) / LIDAR_MAX_M
            reward = float(
                12.0 * (proximity - COLLISION_M / LIDAR_MAX_M)
                + 3.0 * commanded_kmh
            )
            if truncated:
                self._set_motion(0.0, 0.0)

        return obs, float(reward), terminated, truncated, {"reason": reason}


def main():
    parser = argparse.ArgumentParser(description="PPO CoVAPSy Webots")
    parser.add_argument("--steps", type=int, default=1_000_000,
                        help="Nombre de transitions PPO")
    parser.add_argument("--output", default="PPO_results",
                        help="Nom du modele sauvegarde (sans .zip)")
    args = parser.parse_args()

    env = WebotsGymEnvironment()
    try:
        model = PPO(
            "MultiInputPolicy",
            env,
            learning_rate=5e-4,
            verbose=1,
            # device="cpu",
            tensorboard_log="./PPO_Tensorboard",
        )
        model.learn(total_timesteps=args.steps)
        model.save(args.output)
        print(f"Modele enregistre : {args.output}.zip")
    finally:
        env._set_motion(0.0, 0.0)
        env.close()


if __name__ == "__main__":
    main()
