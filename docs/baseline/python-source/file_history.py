"""Operator file preferences, independent of machine calibration and Home."""
import json,os
from pathlib import Path


class FileHistory:
    def __init__(self,path):
        self.path=Path(path);self.folder='';self.recent=[]
        if self.path.exists():
            try:
                data=json.loads(self.path.read_text(encoding='utf-8'))
                if not isinstance(data,dict):return
                self.folder=data.get('folder','') if isinstance(data.get('folder',''),str) else ''
                recent=data.get('recent',[])
                self.recent=[p for p in recent if isinstance(p,str)][:12] if isinstance(recent,list) else []
            except (OSError,ValueError,TypeError):pass

    def opened(self,path):
        value=str(Path(path).resolve());self.folder=str(Path(value).parent)
        self.recent=[value]+[p for p in self.recent if os.path.normcase(p)!=os.path.normcase(value)]
        self.recent=self.recent[:12]
        self.path.parent.mkdir(parents=True,exist_ok=True)
        temporary=self.path.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(folder=self.folder,recent=self.recent),indent=2),encoding='utf-8')
        os.replace(temporary,self.path)
