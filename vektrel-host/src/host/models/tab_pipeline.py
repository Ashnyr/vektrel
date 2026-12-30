import tui
from host.style import *
from host.messages import *
from host.paths import CONFIG_FILE
from tui.colors import *
from tui.elements import *
from tui.containers import Container
from tui.widgets.text_input import *
from tomlkit import parse, dump

class SettingRow:
    def __init__(self, label: str, placeholder: str = ''):
        self.label = label
        self.text_input = TextInputModel()
        self.placeholder = placeholder
        self.focused = False
        
    def bind_pipeline_doc(self, doc: dict, key, default: str):
        self.pipeline_doc = doc
        self.key = key
        
        if key not in self.pipeline_doc:
            self.pipeline_doc[key] = default
            
        self.text_input.set_value(self.pipeline_doc[key])
        
    def commit(self):
        self.pipeline_doc[self.key] = self.text_input.value
        
    def select(self):
        self.text_input.select_all()
        return self.text_input.focus(clear_selection=False)
    
    def deselect(self):
        return self.text_input.blur()
        
    def update(self, msg):
        return self.text_input.update(msg)
        
    def view(self):
        selected = self.text_input.focused()
        focus = s_main('●') if selected else s_main('>') if self.focused else ' '
        
        if len(self.text_input.value) == 0:
            x = 97 - len(self.placeholder)
        else:
            x = 97 - len(self.text_input.value)
        
        yield Container() \
            .horizontal() \
            .add(Text(f'{focus} {bold(self.label)}')) \
            .add(
                TextInput(self.text_input) \
                    .prompt(' ') \
                    .prompt_focused(s_main('>')) \
                    .placeholder(self.placeholder) \
                    .x(x)
            ) \
            .height(1) \
            

class PipelineTab:
    def __init__(self):
        self.focused = False
        self.focus_index = -1
        self.selected_index = -1
        self.toml_file_setting = SettingRow('vpype toml path :', '(write path)')
        self.gwrite_profile_setting = SettingRow('gwrite profile  :', '(write profile)')
        
        self.setting_rows = [
            self.toml_file_setting,
            self.gwrite_profile_setting,
        ]
        
    @tui.command
    def load_pipelie_config(self):
        try:
            with open(CONFIG_FILE, 'a+', encoding='utf-8') as f:
                    f.seek(0)
                    content = f.read()
                    
            self.doc = parse(content)
                
            if not 'pipeline' in self.doc:
                self.doc['pipeline'] = {}
                
            doc = self.doc['pipeline']
            self.toml_file_setting.bind_pipeline_doc(doc, 'vpype-c-path', '~/.vpype.toml')
            self.gwrite_profile_setting.bind_pipeline_doc(doc, 'gwrite-profile', 'plotter')
        except:
            return lambda: ErrorMsg('Failed to read config.toml')
        
    def save_toml(self):
        try:
            with open(CONFIG_FILE, "w") as f:
                dump(self.doc, f)
        except: pass
        
    def update(self, msg):
        cmds = tui.Cmds()
        
        match msg:
            case tui.StartMsg():
                cmds.perform(self.load_pipelie_config())
                            
            case TabFocusedMsg(index):
                self.focused = index == 1
                if self.focused:
                    cmds.perform(self.load_pipelie_config())
            
            case tui.KeyPressMsg(key='up') if self.focused:
                if self.selected_index < 0:
                    cmds.perform(lambda: BlurTerminalMsg())
                    self.setting_rows[self.focus_index].focused = False
                    self.focus_index = (self.focus_index - 1) % (len(self.setting_rows))
                    self.setting_rows[self.focus_index].focused = True
                
            case tui.KeyPressMsg(key='down') if self.focused:
                if self.selected_index < 0:
                    if self.focus_index >= len(self.setting_rows) - 1:
                        self.focus_index = -1
                        cmds.perform(lambda: FocusTerminalMsg())
                    else:
                        cmds.perform(lambda: BlurTerminalMsg())
                        self.setting_rows[self.focus_index].focused = False
                        self.focus_index = (self.focus_index + 1) % (len(self.setting_rows))
                        self.setting_rows[self.focus_index].focused = True
                
            case tui.KeyPressMsg(key='enter') if self.focused:
                if self.selected_index >= 0:
                    self.setting_rows[self.selected_index].commit()
                    self.save_toml()
                    cmds.perform(self.setting_rows[self.selected_index].deselect())
                    self.selected_index = -1
                    
                elif self.focus_index >= 0:
                    cmds.perform(self.setting_rows[self.selected_index].deselect())
                    self.selected_index = self.focus_index
                    cmds.perform(self.setting_rows[self.selected_index].select())
                    
            case TerminalFocusedMsg() if self.focused:
                self.setting_rows[self.focus_index].focused = False
                cmds.perform(self.setting_rows[self.selected_index].deselect())
                self.selected_index = -1
        
        cmds.perform(self.setting_rows[self.focus_index].update(msg))
        
        return tui.batch(*cmds)
    
    def view(self):
        yield Text(s_sep('─'*102))
        
        for row in self.setting_rows:
            yield from row.view()

        yield Space(29)