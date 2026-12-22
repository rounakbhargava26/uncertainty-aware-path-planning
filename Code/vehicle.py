class Vehicle:
    def __init__(self, start):
        self.x, self.y = start
        self.path = [start]

    def move(self, next_pos):
        self.x, self.y = next_pos
        self.path.append(next_pos)
