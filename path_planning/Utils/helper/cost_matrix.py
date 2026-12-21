import math
import csv

from Utils.helper.geodesy import Geodesy
from Utils.helper.turn_generation import GenerateTurn

class TurnCostGraph:
    def __init__(
        self,
        tracks,
        turning_radius,
        implement_width,
        penalty=math.inf
    ):
        self.tracks = tracks
        self.turning_radius = turning_radius
        self.implement_width = implement_width

        self.min_skipped_tracks = max(
            0,
            math.ceil((4 * turning_radius) / implement_width) - 1
        )
        self.penalty = penalty
        self.generator = GenerateTurn()
        self.endpoints = []

        for track in tracks:

            self.endpoints.extend(
                (track[0], track[1])
            )

        self.n = len(self.endpoints)

        self.graph = {
            i: {} for i in range(self.n)
        }


    def add_edge(self, source, target, weight):
        self.graph[source][target] = weight
        self.graph[target][source] = weight


    def calculate_turn_cost(self, i, j):

        source_track = i // 2

        src_start = self.endpoints[
            2 * source_track + (1 if i % 2 == 0 else 0)
        ]

        src_exit = self.endpoints[i]

        target = self.endpoints[j]

        bearing = Geodesy.angle(
            src_start,
            src_exit
        )[0]

        path, length = self.generator.flatturn(
            src_exit,
            target,
            self.turning_radius,
            1,
            bearing,
            return_length=True
        )

        if path is None or len(path) < 2:
            return math.inf

        if math.isfinite(length):
            return length

        return math.inf


    def build_graph(self):

        for i in range(self.n):

            source_track = i // 2

            for j in range(self.n):

                target_track = j // 2

                #Same node or same track
                if i == j or source_track == target_track:

                    self.add_edge(i, j, 0.0)
                    continue

                #Minimum skipped tracks
                if abs(source_track - target_track) <= self.min_skipped_tracks:
                    continue

                #Different endpoint
                if (i % 2) != (j % 2):

                    self.add_edge(
                        i,
                        j,
                        self.penalty
                    )
                    continue

                #Calculate turn distance
                cost = self.calculate_turn_cost(i, j)
                cost = round(float(cost), 2)

                if math.isfinite(cost):
                    self.add_edge(i, j, cost)

        return self.graph

    def get_cost_matrix(self):
        costs = [[math.inf] * self.n for _ in range(self.n)]

        for source, neighbors in self.graph.items():
            for target, weight in neighbors.items():
                costs[source][target] = weight
        return costs

    def save_csv(
        self,
        filename="turn_cost_matrix.csv"
    ):
        costs = self.get_cost_matrix()

        with open(
            filename,
            mode="w",
            newline=""
        ) as file:

            writer = csv.writer(file)

            writer.writerow(
                [""] + list(range(1, self.n + 1))
            )

            for i, row in enumerate(costs, start=1):
                writer.writerow([
                    i,
                    *[
                        "inf" if math.isinf(value)
                        else value
                        for value in row
                    ]
                ])

        print(f"Cost matrix saved to: {filename}")

        return costs
