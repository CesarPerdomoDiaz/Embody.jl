- An `Integrator` that is held at a limit stays exactly there until its input turns. Before, rounding could carry it past the
  limit unseen, so that it left the limit too late, or make the solver take very many tiny steps
