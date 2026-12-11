def mover_tras(rot=360, v=tras):
    if MA and MB:
        MA.run_angle(v, rot, wait=False)
        MB.run_angle(v, rot, wait=True)
