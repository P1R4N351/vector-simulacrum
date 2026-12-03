"""Predict post-release tap changes from preceding packet-counter observations."""
import csv
import gzip
from pathlib import Path
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
with (here/"history.csv").open() as f:
    cases=list(csv.DictReader(f))
out=[]
fig,axes=plt.subplots(1,2,figsize=(10,4),sharey=True,layout="constrained")
for ax,(run,record,anchor) in zip(axes,[
        ("shelf",here/"../../S22B/cube.csv.gz",37.020336),
        ("pickup",here/"../../../R5/cube.csv.gz",39.980848)]):
    with gzip.open(record,"rt") as f:
        packets=[r for r in csv.DictReader(f) if int(r["slot"])==0]
    k=next(i for i,r in enumerate(packets) if float(r["sec"])==anchor)
    # Stop at the last observation strictly preceding the alignment packet.
    j=next(i for i in range(k-1,0,-1) if packets[i]["tap"]!=packets[i-1]["tap"])
    assert (int(packets[j]["tap"])-int(packets[j-1]["tap"]))%256==1
    for phase in sorted({int(c["phase_ms"]) for c in cases if c["release"]==run}):
        sweep={int(c["initial_refractory_frames"]):c for c in cases if c["release"]==run and int(c["phase_ms"])==phase}
        end=int(sweep[0]["first_packet_step_ms"])
        frames_to_anchor=(end+(1050+phase)%2)//2
        for missing in range(5):
            states=[]
            for age_in_packet in range(15):
                age=(k-j+missing)*15+age_in_packet-frames_to_anchor
                assert age>=0
                # On the registering frame the counter sets debounce to 80 then decrements.
                states.append(max(0,79-age))
            expected_anchor=(int(packets[k]["tap"])-int(packets[k-1]["tap"]))%256
            matched=sum(int(sweep[s]["matched"]) and int(sweep[s]["counter_at_anchor"])==expected_anchor for s in states)
            out.append([run,phase,k-j,missing,min(states),max(states),matched,len(states)])
        data=[r for r in out if r[:2]==[run,phase]]
        ax.plot([r[3] for r in data],[r[6] for r in data],"o-",label=f"{phase} ms phase")
    ax.set(title=run,xlabel="Assumed missed packets after prior tap",xticks=range(5),ylim=(-.5,15.5))
    ax.legend()
axes[0].set_ylabel("Matching chip-frame positions out of 15")
fig.savefig(here/"preceding.png",dpi=160)
with (here/"preceding.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("release phase_ms received_packet_distance extra_packet_periods min_remaining_frames max_remaining_frames matched_frame_positions total_positions".split())
    w.writerows(out)
for r in out: print(*r)
