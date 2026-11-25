"""Release CPU0 only when paused at the verified firmware's boot vector with S3 released."""
from pathlib import Path
import json
import sys
from install import BASE,WHEELS,get,levels,m,open_board,reg,require,sha

if __name__=="__main__":
    record=json.loads((Path(sys.argv[1])/"verified.json").read_text())
    open_board()
    try:
        require(sha(get(BASE,16384))==record["readback"] and sha(get(0xa0240000,12752))==WHEELS,"flash identity")
        require(m.corestate(0)==3 and reg(0xf881fe08)==BASE+32,"not at paused boot vector")
        require(reg(0xf003c024)&128 and levels()==[0,0],"key or outputs")
        require(m.runcore(0),"release failed")
    finally:m.finish()
