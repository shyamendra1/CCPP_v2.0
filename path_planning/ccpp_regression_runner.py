"""Run against YOUR installed working CCPP package. Standard library only.
Usage: python ccpp_regression_runner.py PROJECT_ROOT farms.json report.json
"""
import sys, json, time, traceback, contextlib, io
from pathlib import Path

def main(project, farms_file, output):
    sys.path.insert(0,str(Path(project).resolve()))
    from Utils.generate_path import Path_plan
    farms=json.loads(Path(farms_file).read_text(encoding='utf-8'))
    report=[]
    for farm in farms:
        name=farm.get('name','unnamed')
        vertices=farm['boundary']
        boundary=[[vertices[i],vertices[(i+1)%len(vertices)]] for i in range(len(vertices))]
        start=time.perf_counter()
        row={'field':name,'status':'failed','seconds':None,'points':0,'error':None}
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                planner=Path_plan(boundary,str(Path(output).with_name('ccpp_tmp_result.json')),2.2,4.4,2.2,name)
                points,headland=planner.path()
            row['points']=len(points)
            row['status']='generated' if points else 'empty'
            row['warnings']=getattr(planner,'planning_warnings',[])
            row['headland_items']=len(headland)
        except Exception as exc:
            row['error']=str(exc)
            row['error_type']=type(exc).__name__
        row['seconds']=round(time.perf_counter()-start,3)
        report.append(row)
        print(name,row['status'],row['seconds'],row.get('error','') or '')
        Path(output).write_text(json.dumps(report,indent=2),encoding='utf-8')
    print('generated',sum(r['status']=='generated' for r in report),'of',len(report))

if __name__=='__main__':
    if len(sys.argv)!=4:
        raise SystemExit('Usage: python ccpp_regression_runner.py PROJECT_ROOT farms.json report.json')
    main(*sys.argv[1:])
