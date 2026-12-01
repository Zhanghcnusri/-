"""Evolutionary search over fixed-width sequences of discrete actions."""


def evolve(score, width, action_count, rng, population=16, generations=5):
    population = max(6, population)
    pool = [tuple(rng.randrange(action_count) for _ in range(width))
            for _ in range(population)]
    seed_count = min(3, width)
    pool[:seed_count] = [tuple((i+j) % action_count for j in range(width))
                         for i in range(seed_count)]
    best = None
    for _ in range(generations):
        ranked = sorted(((score(genes), genes) for genes in pool), reverse=True)
        best = ranked[0]
        elites = [genes for _, genes in ranked[:max(2, population//4)]]
        pool = elites.copy()
        while len(pool) < population:
            a, b = rng.choice(elites), rng.choice(elites)
            child = tuple(rng.choice((a[i], b[i])) for i in range(width))
            if rng.random() < .65:
                j = rng.randrange(width)
                child = child[:j] + (rng.randrange(action_count),) + child[j+1:]
            pool.append(child)
    return best
