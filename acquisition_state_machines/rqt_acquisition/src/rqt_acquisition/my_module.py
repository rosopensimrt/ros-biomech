#!/usr/bin/env python3

import os
import sip
import rospy
import rospkg

from qt_gui.plugin import Plugin
from python_qt_binding import loadUi
from python_qt_binding.QtWidgets import QWidget, QFileSystemModel, QTreeView, QDirModel, QTreeWidgetItemIterator
from python_qt_binding.QtGui import QIcon
import python_qt_binding.QtGui as QtGui
import python_qt_binding.QtCore as QtCore
from std_srvs.srv import Empty, EmptyResponse
import subprocess
from flexbe_msgs.msg import OutcomeRequest, BehaviorLog
from std_msgs.msg import String
import traceback
import glob
import re
import shutil
import datetime

rospack = rospkg.RosPack()
MY_pkg_path = rospack.get_path("rqt_acquisition")
sample_notebook=os.path.join(MY_pkg_path, "standard_analysis.ipynb")
new_header = """

### NAME OF ACTIVITY: {activity}

SESSION ID: {session_num}

SUBJECT ID: {subject}

GENERATED DATE: {date_string}

"""


def text_to_ipynblines(text):
    new_str = ""
    for line in text.split("\n"):
        new_str +='"' + line + r'\n",'+'\n'

    return new_str

def generate_custom_ipynb(new_ipynb_name, updated_header, activity,subject,session_num,weight):
    #shutil.copy(sample_notebook, new_ipynb_name)
    with open(sample_notebook,'r') as file:
        my_notebook = file.read()
    my_notebook = my_notebook.replace("ik.sto","ik_lower.sto")
    my_notebook = my_notebook.replace("%%ACTION%%",activity)
    #rospy.logwarn(my_notebook)
    my_notebook = my_notebook.replace("%%SUBJECT%%",subject)
    #rospy.logerr(my_notebook)
    my_notebook = my_notebook.replace("%%WEIGHT%%",str(weight))
    #rospy.loginfo(my_notebook)
    date_ = datetime.datetime.now()
    date_str = date_.strftime("%Y-%m-%d %I:%M:%S %p")
    format_dic = {"session_num": session_num,"subject":subject,"activity":activity, "date_string":date_str}
    my_notebook = my_notebook.replace(r'"%%HEADER%%\n",',text_to_ipynblines(updated_header.format(**format_dic)))
    #rospy.logwarn(my_notebook)
    rospy.loginfo(f"generating notebook: {new_ipynb_name}")
    with open(new_ipynb_name,'w') as file:
        file.write(my_notebook)



def segment_activity_from_counter(activity_name):
    counter = 0
    match = re.match(r"([a-z]+)([0-9]+)", activity_name, re.I)
    if match:
        rospy.loginfo("found a trial counter, will remove it to get the activity name")
        items = match.groups()
        if len(items) >= 2:
            activity_name = "".join(items[:-1])
            counter = int(items[-1])
        else:
            rospy.logerr(activity_name)
            rospy.logerr(items)
    else:
        rospy.logwarn("regex didnt find counter!"+activity_name)

    return activity_name, counter

def print_events(obj):
    rospy.logdebug(obj)
    a = dir(obj)
    for prop in a:
        if "Event" in prop:
            rospy.logdebug(prop)

def check_if_lib_moment_arm_exists_at_path(some_file_with_complete_path):
    directory = os.path.dirname(some_file_with_complete_path)
    file_shenanigans = os.path.basename(some_file_with_complete_path)
    filename, extension = os.path.splitext(file_shenanigans)
    rospy.logdebug(directory)
    rospy.logdebug(file_shenanigans)
    desired_lib_name = construct_lib_name_from_osim_name(filename)

    #lib_path =os.path.join(directory,desired_lib_name)
    lib_path =os.path.join("/catkin_ws/devel/lib/",desired_lib_name)
    return os.path.exists(lib_path), lib_path

def construct_lib_name_from_osim_name(osim_name):
    return "libMomentArm_"+osim_name+".so"

def create_path_label(subject_id, activity_name, session_num):
    rospy.logdebug(subject_id)
    rospy.logdebug(activity_name)
    rospy.logdebug(session_num)
    return os.path.join("/srv/host_data/RTValidation", subject_id,session_num)

def validate_model(model_file):
    #return True

    rospy.loginfo(f"trying to validate model {model_file}")
    ## this is totally specific to AR and the way the things are working right now
    ## I will check if I have C7 defined, because if it doesn't using AR will crash the system
    with open(model_file) as f:
        contents = f.read()
        if "C7" in contents:
            return True
        else:
            return False

## Subject weight/height from the selected model (added 2026-12-02).
## weight: sum of the Body masses in the .osim (amputeeScale.py v2 asserts this equals
##         the measured body weight incl. prosthesis).
## height: an .osim has no stature, so it is taken from the amputeeScale.py output
##         <subject>_scaling_summary.json (inputs.measurements_mm.Body_height), searched next
##         to the model and in SCALING_SUMMARY_DIRS; else from a name like gait1992_175 -> 1.75 m.
SCALING_SUMMARY_DIRS = ["/srv/host_data/opensim-models/workspace"]

## Model type (added 2026-12-02): from the foot bodies (left calcn_l|foot_l, right calcn_r|foot_r),
## looked up in acquisition_of_raw_data/config/model_types.yaml -> imu_yaml_file, imu_list, feet.
def load_model_types():
    import yaml
    try:
        path = os.path.join(rospkg.RosPack().get_path("acquisition_of_raw_data"), "config", "model_types.yaml")
        with open(path) as f:
            return yaml.safe_load(f)
    except Exception as e:
        rospy.logerr(f"could not load model_types.yaml: {e}")
        return {}

def model_type_from_bodies(body_names, model_types):
    names = set(body_names)
    left = "calcn_l" if "calcn_l" in names else ("foot_l" if "foot_l" in names else None)
    right = "calcn_r" if "calcn_r" in names else ("foot_r" if "foot_r" in names else None)
    for mtype, entry in model_types.items():
        if list(entry.get("feet", [])) == [left, right]:
            return mtype, entry
    return None, None

def subject_info_from_model(model_file, model_types=None):
    """returns dict(mass, mass_source, height, height_source, model_type, foot_left_name,
    foot_right_name, imu_yaml_file, imu_list); unknown numbers are -1, unknown strings \"\" """
    import json
    import xml.etree.ElementTree as ET
    info = {"mass": -1, "mass_source": "unknown", "height": -1, "height_source": "unknown",
            "model_type": "", "foot_left_name": "", "foot_right_name": "", "imu_yaml_file": "", "imu_list": []}
    if not model_file or not os.path.isfile(model_file):
        return info
    try:
        root = ET.parse(model_file).getroot()
        bodies = root.findall(".//BodySet/objects/Body")
        if bodies:
            info["mass"] = sum(float(b.findtext("mass", "0")) for b in bodies)
            info["mass_source"] = "model mass"
        mtype, entry = model_type_from_bodies([b.get("name") for b in bodies], model_types or {})
        if mtype:
            info.update(model_type=mtype, foot_left_name=entry["feet"][0], foot_right_name=entry["feet"][1],
                        imu_yaml_file=entry["imu_yaml_file"], imu_list=list(entry["imu_list"]))
        else:
            rospy.logwarn(f"{model_file}: unknown model type (foot bodies not in model_types.yaml)")
    except Exception as e:
        rospy.logwarn(f"could not read bodies from {model_file}: {e}")

    stem = os.path.splitext(os.path.basename(model_file))[0]
    subject = re.sub(r"_Scaled$", "", stem)
    for d in [os.path.dirname(model_file)] + SCALING_SUMMARY_DIRS:
        summary = os.path.join(d, f"{subject}_scaling_summary.json")
        if not os.path.isfile(summary):
            continue
        try:
            with open(summary) as f:
                inputs = json.load(f)["inputs"]
            h_mm = inputs.get("measurements_mm", {}).get("Body_height")
            if h_mm:
                info["height"] = float(h_mm) / 1000.0
                info["height_source"] = summary
            w = inputs.get("weight_kg")
            if w and info["mass"] > 0 and abs(float(w) - info["mass"]) > 0.5:
                rospy.logwarn(f"{summary} says weight {w} kg but the model mass is {info['mass']:.1f} kg; using the model mass")
            break
        except Exception as e:
            rospy.logwarn(f"could not read {summary}: {e}")
    if info["height"] < 0:
        m = re.search(r"_(\d{3})$", stem)  # e.g. height_adjusted/gait1992_175.osim
        if m and 100 <= int(m.group(1)) <= 230:
            info["height"] = int(m.group(1)) / 100.0
            info["height_source"] = "model file name"
    return info



class MyPlugin(Plugin):

    def __init__(self, context):
        super(MyPlugin, self).__init__(context)
        # Give QObjects reasonable names
        self.setObjectName('MyPlugin')

        self.weight = -1
        self.height = -1
        self.weight_source = "unknown"
        self.height_source = "unknown"
        self._subject_info = subject_info_from_model("")
        self._subject_info_model = None
        self._subject_title = None
        self._model_types = load_model_types()
        self.model_type = ""
        self.foot_left_name = ""
        self.foot_right_name = ""
        self.imu_yaml_file = ""
        self.imu_list = []
        
        self.sr = rospy.Service("/rqt_acquisition/set_running", Empty, self.set_running)
        self.sw = rospy.Service("/rqt_acquisition/update_widgets", Empty, self.update_widget_states)
        self.sp = rospy.Service("/rqt_acquisition/refresh_paths", Empty, self.refresh_path_service)


        # Process standalone plugin command-line arguments
        from argparse import ArgumentParser
        parser = ArgumentParser()
        # Add argument(s) to the parser.
        parser.add_argument("-q", "--quiet", action="store_true",
                      dest="quiet",
                      help="Put plugin in silent mode")
        args, unknowns = parser.parse_known_args(context.argv())
        if not args.quiet:
            print('arguments: ', args)
            print('unknowns: ', unknowns)

        # Create QWidget
        self._widget = QWidget()
        # Get path to UI file which should be in the "resource" folder of this package
        ui_file = os.path.join(rospkg.RosPack().get_path('rqt_acquisition'), 'resource', 'MyPlugin.ui')
        # Extend the widget with all attributes and children from UI file
        loadUi(ui_file, self._widget)
        # Give QObjects reasonable names
        self._widget.setObjectName('MyPluginUi')
        # Show _widget.windowTitle on left-top of each plugin (when 
        # it's set in _widget). This is useful when you open multiple 
        # plugins at once. Also if you open multiple instances of your 
        # plugin at once, these lines add number to make it easy to 
        # tell from pane to pane.
        if context.serial_number() > 1:
            self._widget.setWindowTitle(self._widget.windowTitle() + (' (%d)' % context.serial_number()))
        # Add widget to the user interface

        self._widget.start_button.setIcon(QIcon.fromTheme('media-record'))
        self._widget.start_button.clicked[bool].connect(self._handle_start_clicked)
        self._widget.stop_button.setIcon(QIcon.fromTheme('media-playback-stop'))
        self._widget.stop_button.clicked[bool].connect(self._handle_stop_clicked)
        self._widget.set_and_go_button.setIcon(QIcon.fromTheme('media-playback-start'))
        self._widget.set_and_go_button.clicked[bool].connect(self._handle_set_and_go_clicked)
        self._widget.another_button.setIcon(QIcon.fromTheme('media-skip-forward'))
        self._widget.another_button.clicked[bool].connect(self._handle_another_clicked)

        self._widget.calibrate_button.clicked[bool].connect(self._handle_calibrate_clicked)
        self._widget.turn_on_button.clicked[bool].connect(self._handle_turn_on_clicked)
        self._widget.don_button.clicked[bool].connect(self._handle_don_clicked)
        self._widget.do_set_name_button.clicked[bool].connect(self._handle_do_set_name_clicked)

        self._widget.turn_on_insoles_button.clicked[bool].connect(self._handle_turn_on_insoles_clicked)

        self._widget.generate_lib_moment_arm_button.clicked[bool].connect(self._handle_lib_moment_clicked)
        self._widget.generate_action_notebook_button.clicked[bool].connect(self._generate_notebook_clicked)
        

        self.flexbe_commander_publisher = rospy.Publisher("/flexbe/command/transition", OutcomeRequest, queue_size=1)
        self.state_subscriber           = rospy.Subscriber("/flexbe/behavior_update", String, callback=self.update_state, queue_size=1)
        self.flexbe_log_subscriber           = rospy.Subscriber("/flexbe/log", BehaviorLog, callback=self.update_log, queue_size=1)

        if True:
            model = QFileSystemModel()


            models_path ="/srv/host_data/models/height_adjusted" 
            if os.path.exists(models_path):
                model.setRootPath(models_path)
            else:
                model.setRootPath("/srv/host_data/")
            model.removeColumns(1,2)
            model.setNameFilters(["*.osim"])
            model.setNameFilterDisables(False)
        if False:
            rospy.logdebug(dir(model))
            rospy.logdebug(model.columnCount())
            rospy.logdebug(model.removeColumn(1))
            rospy.logdebug(model.beginRemoveColumns)
            rospy.logdebug(help(model.beginRemoveColumns))
            rospy.logdebug(model.columnCount())
            rospy.logdebug(model.rootPath())
            rospy.logdebug(model.rootDirectory())
            #rospy.logdebug(model.size())
            #rospy.logdebug(model.event())

        if True:
            #rospy.logerr(dir(self._widget.model_selector.SelectedClicked))
            self._widget.keyPressEvent = self._handle_model_changed_keypress

            self._widget.model_selector.setModel(model)
            self._widget.model_selector.setColumnHidden(1,True)
            self._widget.model_selector.setColumnHidden(2,True)
            self._widget.model_selector.setColumnHidden(3,True)
            self._widget.model_selector.expandAll()
            
            self._widget.model_selector.viewport().installEventFilter(self)

        self.my_namespace = 'rqt_acquisition'

        self._widget.calibrate_button.setStyleSheet("font-size: 24px;");
        self._widget.start_button.setStyleSheet("font-size: 24px;");
        self._widget.stop_button.setStyleSheet("font-size: 24px;");

        self.model_path = ""
        self.lib_path = ""
        self.lib_path_exists = False
        self.activity_name = ""
        self.subject_id = ""
        self.session_num = ""
        self.save_path = ""
        self.description_text = ""
        self.activity_counter = 0

        self.set_from_params()

        print_events(self._widget.activity_name)
        
        self._widget.activity_name.textChanged.connect(self.update_paths)
        self._widget.session_name.textChanged.connect(self.update_paths)
        self._widget.subject_id_name.textChanged.connect(self.update_paths)
        self._widget.description.textChanged.connect(self.update_paths)
        self._widget.resolved_path_name.textChanged.connect(self.update_path_higher_priority)
        #self._widget.subject_id_name.changeEvent = self.update_paths

            #print_events(self._widget.model_selector)
        context.add_widget(self._widget)
        
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.timerEvent)
        self.timer.start(1000)
        self.disable_buttons()

    def disable_buttons(self):
        self._widget.calibrate_button.setEnabled(False)
        self._widget.start_button.setEnabled(False)
        self._widget.stop_button.setEnabled(False)
        self._widget.another_button.setEnabled(False)
        self._widget.activity_group.setEnabled(False)
        self._widget.don_button.setEnabled(False)
        self._widget.turn_on_button.setEnabled(False)
        self._widget.turn_on_insoles_button.setEnabled(False)
        self._widget.do_set_name_button.setEnabled(False)
        self._widget.generate_action_notebook_button.setEnabled(False)

    def update_state(self, msg):
        self.disable_buttons()
        self._widget.current_state_text.setText("Current State:"+msg.data)
        if msg.data == "/Get_Ready_For_Calibration":
            self._widget.calibrate_button.setEnabled(True)
        if msg.data == "/Start_Recording_Question_Mark":
            self._widget.start_button.setEnabled(True)
        if "/Recording" in msg.data:
            self._widget.stop_button.setEnabled(True)
        if msg.data == "/Record_Another":
            self._widget.generate_action_notebook_button.setEnabled(True)
            self._widget.another_button.setEnabled(True)
        if msg.data == "/Say_To_Change_Name":
            self.update_paths()
            self._widget.activity_group.setEnabled(True)

        if "don_imus" in msg.data:
            self._widget.don_button.setEnabled(True)
        if "turn_on_imus" in msg.data:
            self._widget.turn_on_button.setEnabled(True)
        if "Say_To_Change_Name" in msg.data:
            self._widget.do_set_name_button.setEnabled(True)
        
        if "Turn_On_Insoles" in msg.data:
            self._widget.turn_on_insoles_button.setEnabled(True)


    def set_running(self, req = None):    
        try:
            ## check if stuff works out:
            if not os.path.exists(self.model_path):
                rospy.logfatal("Cannot find model in the specified path. Every node will fail.")
                raise Exception("Model Path doesn't exist! Every node will fail.")
            if not self.lib_path_exists:
                ## maybe I can set it to a default library or something...
                rospy.logwarn("Moment Arm Library not found at current path. SO will fail.")
            if not validate_model(self.model_path):
                raise Exception("This model is invalid!")

            self._widget.model_group.setEnabled(False)
            #self.timer.start(500) ## in ms
        except:
            traceback.print_exc()

        return EmptyResponse()

    def set_from_params(self):
        rospy.logdebug("set_from_params")
        if rospy.has_param(self.my_namespace):
            my_dic = rospy.get_param(self.my_namespace)
            for key, value in my_dic.items():
                setattr(self, key, value)
            self._was_set_to_params = False ## this means that my information is NOT current
        else:
            rospy.logwarn("rqt_acquisition params are not set, they will be set to something.")
            self.set_to_params()
        self.update_widget_states()
            
    def update_subject_from_model(self):
        """weight/height follow the selected model; a FlexBE weight > 0 (param weight_override) wins"""
        if self.model_path != self._subject_info_model:
            self._subject_info_model = self.model_path
            self._subject_info = subject_info_from_model(self.model_path, self._model_types)
            rospy.loginfo(f"subject info from {self.model_path}: {self._subject_info}")
        try:
            override = float(rospy.get_param(f"/{self.my_namespace}/weight_override", 0) or 0)
        except (TypeError, ValueError):
            override = 0
        if override > 0:
            self.weight, self.weight_source = override, "FlexBE override"
        else:
            self.weight, self.weight_source = self._subject_info["mass"], self._subject_info["mass_source"]
        self.height, self.height_source = self._subject_info["height"], self._subject_info["height_source"]
        for key in ("model_type", "foot_left_name", "foot_right_name", "imu_yaml_file", "imu_list"):
            setattr(self, key, self._subject_info[key])
        w = f"{self.weight:.1f} kg ({self.weight_source})" if self.weight > 0 else "weight unknown"
        h = f"{self.height:.2f} m" if self.height > 0 else "height unknown"
        title = f"Model stuff  |  {self.model_type or 'UNKNOWN model type'}  |  subject: {w}, {h}"
        if title != self._subject_title:
            self._subject_title = title
            self._widget.model_group.setTitle(title)
            self._widget.model_group.setToolTip(f"weight from: {self.weight_source}\nheight from: {self.height_source}")

    def set_to_params(self):
        rospy.loginfo("set_to_params")
        self.update_subject_from_model()
        the_params = {  "model_path"        :self.model_path,
                        "lib_path"          :self.lib_path,
                        "activity_name"     :self.activity_name,
                        "subject_id"        :self.subject_id,
                        "session_num"       :self.session_num,
                        "save_path"         :self.save_path,
                        "description_text"  :self.description_text,
                        "weight"            :self.weight,
                        "weight_source"     :self.weight_source,
                        "height"            :self.height,
                        "height_source"     :self.height_source,
                        "model_type"        :self.model_type,
                        "foot_left_name"    :self.foot_left_name,
                        "foot_right_name"   :self.foot_right_name,
                        "imu_yaml_file"     :self.imu_yaml_file,
                        "imu_list"          :self.imu_list}

        rospy.logdebug(the_params)
        for key, value in the_params.items():
            rospy.set_param(f"/{self.my_namespace}/{key}", value )
        

        ### btw, I am runnign this all the time, it's fast, so it doesnt really matter, but maybe consider optimizing
        rospy.logdebug("what I got: "+str(rospy.get_param(f"/{self.my_namespace}")))
        #self.update_widget_states()
        
    def refresh_path_service(self, req = None):
        self.set_from_params()
        return EmptyResponse()

    def update_widget_states(self, req = None):
        rospy.logdebug("updating widget states")
        self._widget.resolved_path_name.setText(   self.save_path )
        self._widget.model_selected_name.setText(self.model_path)
        self.lib_path_exists, self.lib_path = check_if_lib_moment_arm_exists_at_path(self.model_path)
        ##TODO: color change is not repainting, so it was removed.
        if self.lib_path_exists:
            self._widget.lib_moment_arm_text.setText("[V] "+self.lib_path)
            #self._widget.lib_moment_arm_text.setStyleSheet("color: green;")
        else:
            self._widget.lib_moment_arm_text.setText("[X] "+self.lib_path)
            #self._widget.lib_moment_arm_text.setStyleSheet("color: red;")
        #self._widget.lib_moment_arm_text.repaint()
        #self._widget.lib_moment_arm_text.parentWidget().repaint()
        #self._widget.lib_moment_arm_text.parentWidget().parentWidget().repaint()
        #self._widget.repaint()
        self._widget.subject_id_name.setText(self.subject_id)
        self._widget.activity_name.setText(self.activity_name)
        self._widget.session_name.setText(self.session_num)

        ## now update the tree widget

        #model = self._widget.model_selector.model()
        #model.setRootPath(self.model_path)
        #self._widget.model_selector.setModel(model)
        #self._widget.model_selector.reset()
        #self._widget.model_selector.update()
        #index = self._widget.model_selector.selectedIndexes()[0]
        #rospy.logdebug(index)
        #self._widget.model_selector.setExpanded(index, True)
        

        #https://doc.qt.io/qtforpython-6/PySide6/QtWidgets/QTreeWidgetItemIterator.html#PySide6.QtWidgets.QTreeWidgetItemIterator
        
        #it = QTreeWidgetItemIterator(self._widget.model_selector)
        #while it:
        #    index = self._widget.model_selector.indexFromItem(it)
        #    info = self._widget.model_selector.model().fileInfo(index)
        #    if info.absoluteFilePath() == self.model_path:
        #        (it).setSelected(True)
        #        break
        #    it += 1

        return EmptyResponse()

    def update_path_higher_priority(self, event=None):

        self.save_path = self._widget.resolved_path_name.text()
        self.activity_name = self._widget.activity_name.text()
        self.description_text = self._widget.description.toPlainText()
        self.set_to_params()

    def update_paths(self, event=None):
        ## update save_path from subjectid activity and session
        self.subject_id = self._widget.subject_id_name.text()
        self.activity_name = self._widget.activity_name.text()
        self.session_num = self._widget.session_name.text()
                

        self.save_path = create_path_label( self.subject_id, 
                                            self.activity_name,
                                            self.session_num
                ) 
        self._activity_name_bare, self.activity_counter = segment_activity_from_counter(self.activity_name)

        self._widget.resolved_path_name.setText(   self.save_path )
        self.activity_name = self._widget.activity_name.text()
        self.description_text = self._widget.description.toPlainText()
        self.set_to_params()

    def update_things(self, event=None):
        self.model_path = self._widget.model_selected_name.text()
        self.lib_path_exists, self.lib_path = check_if_lib_moment_arm_exists_at_path(self.model_path)
        if self.lib_path_exists:
            self._widget.lib_moment_arm_text.setText("[V] "+self.lib_path)
        else:
            self._widget.lib_moment_arm_text.setText("[X] "+self.lib_path)
        self.set_to_params()
            

    def timerEvent(self):
        #rospy.loginfo("timerEvent triggered")
        self._widget.update()

    def _generate_notebook_clicked(self):
        rospy.loginfo("generate notebook button clicked")
        ## parse bag files if they exist
        activity_name, _ = segment_activity_from_counter(self.activity_name)

        source_topic = "/id_node"
        for bag_file in glob.glob(os.path.join(self.save_path,"*.bag")):
            if activity_name in bag_file:
                p = subprocess.Popen(["rostopic","echo","-b", bag_file,"-p",source_topic], stdout=subprocess.PIPE) #> timings.txt])
                out, err = p.communicate()
                with open(bag_file+"_timings.txt", 'wb') as timings:
                    timings.write(out)

        new_ipynb_name =os.path.join(self.save_path, "%s_analysis.ipynb"%(activity_name)) 
        rospy.loginfo(new_ipynb_name)
        generate_custom_ipynb(new_ipynb_name,new_header,activity_name,self.subject_id,self.session_num, self.weight)

    def _handle_lib_moment_clicked(self):
        rospy.loginfo("lib_moment clicked!")
        self._widget.generate_lib_moment_arm_button.setEnabled(False)
        previous_text = self._widget.generate_lib_moment_arm_button.text()
        self._widget.generate_lib_moment_arm_button.setText("Generating...")

        path_to_generate_lib_at = os.path.splitext(self.lib_path)[0]
        
        if not "/srv/host_data/models" == os.path.dirname(self.model_path):
            shutil.copy(self.model_path,"/srv/host_data/models/")
        #subprocess.run(f"python3 /catkin_ws/src/ros_biomech/lib_moment_arm/symbolic_moment_arm_v40.py --model={self.model_path} --results_destination={path_to_generate_lib_at}",shell=True)
        subprocess.run(f"/usr/bin/catkin_build_ws.bash --pkg lib_moment_arm -DSINGLE_TARGET_FILE={self.model_path}" ,shell=True)
        #my_so_files = os.path.join(path_to_generate_lib_at,"*.so")
        #for fi in my_so_files:
        #    shutil.copy(fi, self.lib_path)

        self._widget.generate_lib_moment_arm_button.setText(previous_text)
        self._widget.generate_lib_moment_arm_button.setEnabled(True)
        self.update_things()
    
    def _handle_start_clicked(self):
        rospy.loginfo("start clicked!")

        start_msg = OutcomeRequest()
        start_msg.outcome = 0
        start_msg.target = 'Start_Recording_Question_Mark'
        self.flexbe_commander_publisher.publish(start_msg)

        self.set_from_params()
        self.set_running()
        self._widget.start_button.setEnabled(False)


    def _handle_stop_clicked(self):
        rospy.loginfo("stop clicked!")
        self._widget.stop_button.setEnabled(False)
        stop_msg = OutcomeRequest()
        stop_msg.outcome = 0
        stop_msg.target = 'Recording'
        self.flexbe_commander_publisher.publish(stop_msg)
        self.set_from_params()


    def _handle_model_changed_keypress(self,event):

        key = event.key()
        ## this only works for keyboard presses
        if key == self._widget.model_selector.SelectedClicked:
            rospy.loginfo("SelectedClicked")
        if key == self._widget.model_selector.DoubleClicked:
            rospy.loginfo("DoubleClicked")
        rospy.loginfo(dir(event))
        rospy.loginfo(key)

    def _handle_set_and_go_clicked(self):
        rospy.loginfo("set and go clicked!")
        ## check if model exists first 
        if not os.path.exists(self.model_path):
            ## how a dialog?
            return
        try:
            command_msg = OutcomeRequest()
            command_msg.outcome = 0
            command_msg.target = 'Load_Combined_Perspective'
            self.flexbe_commander_publisher.publish(command_msg)
            #self._widget.model_group.setEnabled(Falseart)
        except:
            traceback.print_exception()
        
        self._widget.set_and_go_button.setEnabled(False)
    
    def _handle_another_clicked(self):
        rospy.loginfo("another clicked!")
        self.activity_counter+=1
        self.activity_name = self._activity_name_bare + str(self.activity_counter)
        self.set_to_params()
        self.update_widget_states()
        try:
            command_msg = OutcomeRequest()
            command_msg.outcome = 0
            command_msg.target = 'Record_Another'
            self.flexbe_commander_publisher.publish(command_msg)
            #self._widget.model_group.setEnabled(Falseart)
            self._widget.another_button.setEnabled(False)
        except:
            traceback.print_exception()

    def _handle_calibrate_clicked(self):
        rospy.loginfo("calibrate_button clicked!")
        try:
            command_msg = OutcomeRequest()
            command_msg.outcome = 0
            command_msg.target = 'Get_Ready_For_Calibration'
            self.flexbe_commander_publisher.publish(command_msg)
            #self._widget.model_group.setEnabled(Falseart)
            self._widget.calibrate_button.setEnabled(False)
        except:
            traceback.print_exception()
            


    def _handle_do_set_name_clicked(self):
        rospy.loginfo("do_set_name_button clicked!")
        try:
            self._widget.do_set_name_button.setEnabled(False)
            command_msg = OutcomeRequest()
            command_msg.outcome = 0
            command_msg.target = 'Say_To_Change_Name'
            self.flexbe_commander_publisher.publish(command_msg)
            #self._widget.model_group.setEnabled(Falseart)
        except:
            traceback.print_exception()
    def _handle_don_clicked(self):
        rospy.loginfo("don_button clicked!")
        try:
            self._widget.don_button.setEnabled(False)
            command_msg = OutcomeRequest()
            command_msg.outcome = 0
            command_msg.target = 'don_imus'
            self.flexbe_commander_publisher.publish(command_msg)
            #self._widget.model_group.setEnabled(Falseart)
        except:
            traceback.print_exception()
    def _handle_turn_on_clicked(self):
        rospy.loginfo("turn_on_button clicked!")
        try:
            self._widget.turn_on_button.setEnabled(False)
            command_msg = OutcomeRequest()
            command_msg.outcome = 0
            command_msg.target = 'turn_on_imus'
            self.flexbe_commander_publisher.publish(command_msg)
            #self._widget.model_group.setEnabled(Falseart)
        except:
            traceback.print_exception()
    def _handle_turn_on_insoles_clicked(self):
        rospy.loginfo("turn_on_insoles_button clicked!")
        try:
            self._widget.turn_on_insoles_button.setEnabled(False)
            command_msg = OutcomeRequest()
            command_msg.outcome = 0
            command_msg.target = 'Turn_On_Insoles'
            self.flexbe_commander_publisher.publish(command_msg)
            #self._widget.model_group.setEnabled(Falseart)
        except:
            traceback.print_exception()

    def eventFilter(self, source, event):
        rospy.logdebug("something")
        self.update_things()
        #self.update_paths()
        if not sip.isdeleted(self._widget.model_selector) and source is self._widget.model_selector.viewport():
            rospy.logdebug("i am from the model selector")
            if isinstance(event, QtGui.QMouseEvent):
                rospy.logdebug("i am a mouse event")
                #rospy.loginfo(event.buttons())
                #rospy.loginfo(dir(event))
                #rospy.loginfo(dir(event.flags()))
                #rospy.loginfo(event.modifiers())
                if event.type() == QtCore.QEvent.MouseButtonDblClick:
                    #rospy.logdebug('meta-double-click')
                    if self._widget.model_selector.selectedIndexes():
                        index = self._widget.model_selector.selectedIndexes()[0]
                        info = self._widget.model_selector.model().fileInfo(index)
                        if ".osim" in info.absoluteFilePath():
                            self.model_path = info.absoluteFilePath()
                            self._widget.model_selected_name.setText(self.model_path)
                            #rospy.logdebug(self.model_path)
                            self.lib_path_exists, self.lib_path = check_if_lib_moment_arm_exists_at_path(self.model_path) 
                        return True
                ## this is not working
                if event.modifiers() == QtCore.Qt.MetaModifier:
                    rospy.logdebug("i am a MetaModifier")
                    if event.type() == QtCore.QEvent.MouseButtonDblClick:
                        rospy.logdebug('meta-double-click')
                        return True
                    if event.type() == QtCore.QEvent.MouseButtonPress:
                        # kill selection when meta-key is also pressed
                        return True
        return super(MyPlugin, self).eventFilter(source, event)


    def shutdown_plugin(self):
        # TODO unregister all publishers here
        self.flexbe_commander_publisher.unregister()
        self.sr.shutdown()
        self.sp.shutdown()
        self.sw.shutdown()

    def save_settings(self, plugin_settings, instance_settings):
        # TODO save intrinsic configuration, usually using:
        # instance_settings.set_value(k, v)
        pass

    def restore_settings(self, plugin_settings, instance_settings):
        # TODO restore intrinsic configuration, usually using:
        # v = instance_settings.value(k)
        pass

    #def trigger_configuration(self):
        # Comment in to signal that the plugin has a way to configure
        # This will enable a setting button (gear icon) in each dock widget title bar
        # Usually used to open a modal configuration dialog
    

    def update_log(self, msg):
        #self._widget.log_box.setText(msg.text)
        # there is the msg.status_code that changes the color of the text here, but i don't know how to format text in QTextEdit element...
        pass 

