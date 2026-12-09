from PySide6 import QtCore, QtWidgets as W
from app.ui.parameters import ParameterPage
from app.plotting.scope import PlotPanel


class TuningPlots(W.QTabWidget):
    """Group graphs by measurement unit; ring choice is display-only."""
    def __init__(self, engine, group, channels, params):
        super().__init__()
        self.panels=[]
        params.notice.hide();params.table.setMinimumHeight(210)
        definitions=engine.profile.channel_definitions(include_hidden=True)
        units={}
        for name in channels:
            unit=definitions.get(name,{}).get('unit','')
            if name=='speed_error':unit='m/s'
            units.setdefault(unit,[]).append(name)
        for unit,names in units.items():
            panel=PlotPanel(engine.store,group+' · '+(unit or '无量纲'),names)
            self.addTab(panel,unit or '无量纲');self.panels.append(panel)
        self.ring=W.QComboBox()
        self.ring.addItem('全部环路','')
        ring_options={
            'Roll':[('角速度内环','r_rate_'),('角度环','r_angle_'),('速度外环','r_vel_')],
            'Angle':[('角度环','r_angle_'),('速度外环','r_vel_')],
            'Pitch':[('角速度内环','p_rate_'),('角度环','p_angle_'),('速度外环','p_vel_')],
            'Yaw':[('角速度环','y_rate_'),('角度环','y_angle_')],
        }.get(group,[])
        for label,prefix in ring_options:
            self.ring.addItem(label,prefix)
        self.ring.setVisible(bool(ring_options))
        self.ring.setToolTip('只筛选参数与选择观测图，不改变车辆测试模式')
        params.layout().itemAt(0).layout().insertWidget(1,self.ring)
        def select():
            params.name_prefix=self.ring.currentData()
            ring=params.name_prefix
            preferred='°/s' if '_rate_' in ring else '°' if '_angle_' in ring else 'cnt/s' if '_vel_' in ring else 'RPM' if '_rcy_' in ring else 'm/s'
            for index,unit in enumerate(units):
                if unit==preferred:self.setCurrentIndex(index);break
            params.update_data()
        self.ring.currentIndexChanged.connect(select)

    def update_data(self):
        panel=self.currentWidget()
        if panel:panel.update_data()
