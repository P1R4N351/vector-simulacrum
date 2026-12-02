// Called immediately after each physics step, when the sensor reads the same solution.
export function contactReader(mj, sim) {
  const names = Array.from({length: sim.model.ngeom}, (_,g) =>
    mj.mj_id2name(sim.model, mj.mjtObj.mjOBJ_GEOM.value, g));
  const force = new mj.DoubleBuffer(6);
  return {
    dispose() { force.delete(); },
    sample() {
      const normal = { rubber: 0, shell: 0, other: 0 };
      const contacts = sim.data.contact;
      try {
        for (let i = 0; i < sim.data.ncon; i++) {
          const c = contacts.get(i);
          try {
            const a = names[c.geom1], b = names[c.geom2];
            const geom = a === "table" ? b : b === "table" ? a : "";
            if (!geom?.startsWith("cube_")) continue;
            mj.mj_contactForce(sim.model, sim.data, i, force);
            const kind = geom.startsWith("cube_rubber_") ? "rubber" :
              geom.startsWith("cube_shell_") ? "shell" : "other";
            normal[kind] += force.GetView()[0];
          } finally { c.delete(); }
        }
      } finally { contacts.delete(); }
      return [normal.rubber, normal.shell, normal.other];
    },
  };
}
