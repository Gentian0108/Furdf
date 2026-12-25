"""假 adsk.core：几何值对象、应用 / 文档、对话框（可预置答案）。"""
import math

from ._base import FakeReadOnlyError, FakeState, _init, _Obj, _Strict


# ---------- 枚举 ----------
class DialogResults:
    DialogError = 0
    DialogOK = 1
    DialogCancel = 2
    DialogYes = 3
    DialogNo = 4


class MessageBoxButtonTypes:
    OKButtonType = 0
    OKCancelButtonType = 1
    RetryCancelButtonType = 2
    YesNoButtonType = 3
    YesNoCancelButtonType = 4


class MessageBoxIconTypes:
    NoIconIconType = 0
    QuestionIconType = 1
    InformationIconType = 2
    WarningIconType = 3


class DocumentTypes:
    FusionDesignDocumentType = 0


# ---------- 几何值对象 ----------
class Point3D(_Strict):
    x = y = z = 0.0

    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)

    @staticmethod
    def create(x=0.0, y=0.0, z=0.0):
        return Point3D(x, y, z)

    def asArray(self):
        return (self.x, self.y, self.z)


class Vector3D(_Strict):
    x = y = z = 0.0

    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)

    @staticmethod
    def create(x=0.0, y=0.0, z=0.0):
        return Vector3D(x, y, z)

    def asArray(self):
        return (self.x, self.y, self.z)


class Point2D(_Strict):
    x = y = 0.0

    def __init__(self, x=0.0, y=0.0):
        self.x, self.y = float(x), float(y)

    @staticmethod
    def create(x=0.0, y=0.0):
        return Point2D(x, y)


class Matrix3D(_Strict):
    """4×4 变换，按行存（和真接口 asArray 的顺序一致）；平移单位 cm。"""

    def __init__(self, cells):
        self._cells = tuple(float(v) for v in cells)

    def getCell(self, row, column):
        return self._cells[row * 4 + column]

    def asArray(self):
        return self._cells


class BoundingBox3D(_Strict):
    minPoint = maxPoint = None

    def __init__(self, lo, hi):
        self.minPoint, self.maxPoint = lo, hi


class BoundingBox2D(_Strict):
    minPoint = maxPoint = None

    def __init__(self, lo, hi):
        self.minPoint, self.maxPoint = lo, hi


class _Surface(_Strict):
    @classmethod
    def cast(cls, obj):
        return obj if isinstance(obj, cls) else None


class Cylinder(_Surface):
    origin = axis = radius = None

    def __init__(self, origin, axis, radius):
        self.origin, self.axis, self.radius = origin, axis, radius


class Plane(_Surface):
    origin = normal = None

    def __init__(self, origin, normal):
        self.origin, self.normal = origin, normal


class SurfaceEvaluator(_Strict):
    def __init__(self, lo, hi):
        self._range = BoundingBox2D(lo, hi)

    def parametricRange(self):
        return self._range


# ---------- 对话框 ----------
class UserInterface(_Strict):
    """answers：多按钮弹窗依次返回的值；files / folders：依次返回的路径（None = 取消）；用完再要抛 AssertionError。"""
    boxes = None  # 测试记录：弹过的窗
    dialogs = None  # 测试记录：发出去的文件 / 文件夹对话框（按创建顺序），可以事后看 initialDirectory

    def __init__(self, answers=(), files=(), folders=(), cancel_when=None):
        self._answers = list(answers)
        self._files = list(files)
        self._folders = list(folders)
        self._cancel_when = cancel_when
        self.boxes = []
        self.dialogs = []

    def messageBox(self, text, title="", buttons=MessageBoxButtonTypes.OKButtonType, icon=MessageBoxIconTypes.NoIconIconType, /):
        self.boxes.append({"text": text, "title": title, "buttons": buttons, "icon": icon})
        if buttons == MessageBoxButtonTypes.OKButtonType:
            return DialogResults.DialogOK
        assert self._answers, f"多按钮弹窗没有预置答案了：{text!r}"
        return self._answers.pop(0)

    def createFileDialog(self):
        self.dialogs.append(FileDialog(self))
        return self.dialogs[-1]

    def createFolderDialog(self):
        self.dialogs.append(FolderDialog(self))
        return self.dialogs[-1]

    def createProgressDialog(self):
        return ProgressDialog(self._cancel_when)


class FileDialog(_Strict):
    title = filter = initialDirectory = filename = ""
    isMultiSelectEnabled = False
    filenames = None

    def __init__(self, ui):
        self._ui = ui
        self.title = ""
        self.filter = ""
        self.initialDirectory = ""
        self.isMultiSelectEnabled = False
        self.filename = ""
        self.filenames = []

    def _next(self):
        assert self._ui._files, "文件对话框没有预置路径了"
        path = self._ui._files.pop(0)
        if path is None:
            return DialogResults.DialogCancel
        self.filename = path
        self.filenames = [path]
        return DialogResults.DialogOK

    def showOpen(self):
        return self._next()

    def showSave(self):
        return self._next()


class FolderDialog(_Strict):
    title = initialDirectory = folder = ""

    def __init__(self, ui):
        self._ui = ui
        self.title = ""
        self.initialDirectory = ""
        self.folder = ""

    def showDialog(self):
        assert self._ui._folders, "文件夹对话框没有预置路径了"
        path = self._ui._folders.pop(0)
        if path is None:
            return DialogResults.DialogCancel
        self.folder = path
        return DialogResults.DialogOK


class ProgressDialog(_Strict):
    """记 title、message、progressValue、sets（赋值次数）；wasCancelled 每次读时问 cancel_when(self)。"""
    title = message = ""
    sets = 0        # 测试记录：progressValue 的赋值次数
    hidden = False  # 测试记录：hide 过没有
    isCancelButtonShown = False  # 和真接口一样默认不显示取消按钮；没显示时 wasCancelled 永远是 False

    def __init__(self, cancel_when):
        self._cancel_when = cancel_when
        self._value = 0
        self.title = ""
        self.message = ""
        self.sets = 0
        self.hidden = False

    def show(self, title, message, minimumValue, maximumValue, delay=0):
        self.title, self.message = title, message
        self._value = minimumValue
        self.hidden = False
        return True

    def hide(self):
        self.hidden = True
        return True

    @property
    def progressValue(self):
        return self._value

    @progressValue.setter
    def progressValue(self, value):
        self._value = value
        self.sets += 1

    @property
    def wasCancelled(self):
        return bool(self.isCancelButtonShown and self._cancel_when and self._cancel_when(self))


# ---------- 材料与外观 ----------
class Color(_Strict):
    red = green = blue = opacity = 0

    def __init__(self, red=0, green=0, blue=0, opacity=255):
        self.red, self.green, self.blue, self.opacity = int(red), int(green), int(blue), int(opacity)

    @staticmethod
    def create(red, green, blue, opacity):
        return Color(red, green, blue, opacity)

    @classmethod
    def cast(cls, obj):
        return obj if isinstance(obj, cls) else None

    def getColor(self):
        return (True, self.red, self.green, self.blue, self.opacity)


class Property(_Strict):
    id = name = ""
    isReadOnly = False
    parent = None

    def __init__(self, id="", name="", *, is_read_only=False, parent=None):
        self.id = str(id)
        self.name = str(name or id)
        self.isReadOnly = bool(is_read_only)
        self.parent = parent

    @classmethod
    def cast(cls, obj):
        return obj if isinstance(obj, cls) else None


class ColorProperty(Property):
    value = None
    values = None
    hasMultipleValues = False

    def __init__(self, id="", value=None, *, name="", values=None, has_multiple_values=False, is_read_only=False, parent=None):
        super().__init__(id, name, is_read_only=is_read_only, parent=parent)
        self.value = value
        self.values = list(values) if values is not None else ([] if value is None else [value])
        self.hasMultipleValues = bool(has_multiple_values)


class Properties(_Strict):
    def __init__(self, items=()):
        self._items = list(items)

    @classmethod
    def cast(cls, obj):
        return obj if isinstance(obj, cls) else None

    @property
    def count(self):
        return len(self._items)

    def item(self, index):
        return self._items[index] if 0 <= index < len(self._items) else None

    def itemById(self, id):
        return next((p for p in self._items if p.id == id), None)

    def itemByName(self, name):
        return next((p for p in self._items if p.name == name), None)

    def __len__(self):
        return len(self._items)

    def __getitem__(self, index):
        return self._items[index]

    def __iter__(self):
        return iter(list(self._items))


class Appearance(_Strict):
    id = name = ""
    hasTexture = False
    color = None

    def __init__(self, name="Appearance", properties=(), *, id="appearance", has_texture=False, color=None):
        self.id = str(id)
        self.name = str(name)
        self.hasTexture = bool(has_texture)
        self.color = color
        self._props = Properties(properties)

    @classmethod
    def cast(cls, obj):
        return obj if isinstance(obj, cls) else None

    @property
    def appearanceProperties(self):
        return self._props


def _appearance_from_rgba(rgba, prop_id="surface_albedo", name="Appearance"):
    col = Color.create(*(int(round(float(c) * 255.0)) for c in rgba))
    return Appearance(name, [ColorProperty(prop_id, col, name=prop_id)])


class Material(_Strict):
    name = ""
    appearance = None

    def __init__(self, name, appearance=None):
        self.name = name
        self.appearance = appearance


class MaterialPreferences(_Strict):
    def __init__(self, design):
        self._design = design

    @property
    def defaultMaterial(self):  # 读文档的 default_material，null 或缺键时抛异常
        info = getattr(self._design, "_doc_info", None) or {}
        name = info.get("default_material")
        if name is None:
            raise RuntimeError("读不到默认材料")
        return Material(name)


class Preferences(_Strict):
    def __init__(self, design):
        self._design = design

    @property
    def materialPreferences(self):
        return MaterialPreferences(self._design)


# ---------- 应用 / 文档 ----------
class DataFile(_Obj):
    def __init__(self, design, id, version):
        _init(self, _design=design, _id=id, _version=version)

    @property
    def id(self):
        return self._id

    @property
    def versionNumber(self):
        return self._version


class Products(_Obj):
    def __init__(self, design):
        _init(self, _design=design)

    def itemByProductType(self, productType):
        return self._design if productType == "DesignProductType" else None

    @property
    def count(self):
        return 1

    def item(self, index):
        return self._design if index == 0 else None


class Document(_Obj):
    """用户的文档（design 的 parentDocument）或临时文档（Documents.add 建的）。"""

    def __init__(self, design, name, saved, dirty, data_id=None, version=None, app=None, record=None):
        _init(self, _design=design, _name=name, _saved=saved, _dirty=dirty, _data_id=data_id, _version=version,
              _app=app, _record=record, _products=Products(design))
        if design is not None:
            object.__setattr__(design, "_document", self)

    @property
    def name(self):
        return self._name

    @property
    def isSaved(self):
        return self._saved

    @property
    def isModified(self):
        return self._dirty

    @property
    def dataFile(self):
        """没保存过的文档返回 None（计划 1 p07 实测，不抛异常）。"""
        if not self._saved or self._data_id is None:
            return None
        return DataFile(self._design, self._data_id, self._version)

    @property
    def products(self):
        return self._products

    def close(self, saveChanges):
        if not self._design.is_temp:
            raise FakeReadOnlyError("不许关用户的文档")
        if self._record["closed"]:
            return False
        self._record["closed"] = True
        self._record["saved"] = saveChanges
        self._app._drop(self)
        return True


class Documents(_Obj):
    def __init__(self, app):
        _init(self, _app=app)

    @property
    def count(self):
        return len(self._app._docs)

    def add(self, documentType, /, *options):
        assert documentType == DocumentTypes.FusionDesignDocumentType, "假 Fusion 只会新建设计文档"
        return self._app._new_temp_document()


class Application:
    _current = None
    _last_design = None    # 测试记录：design_from_dict 最近造的设计；没有传设计给 Application 时，偏好设置取它的文档信息

    def __init__(self, design=None, ui=None):
        self._user_design = design
        self._ui = ui if ui is not None else UserInterface()
        self._docs = [design.parentDocument] if design is not None else []
        self._active = self._docs[0] if self._docs else None
        self._documents = Documents(self)
        if design is not None:
            design.parentDocument._app = self

    @staticmethod
    def get():
        return Application._current

    @property
    def activeProduct(self):
        return self._user_design

    @property
    def activeDocument(self):
        return self._active

    @property
    def documents(self):
        return self._documents

    @property
    def userInterface(self):
        return self._ui

    @property
    def preferences(self):
        return Preferences(self._user_design if self._user_design is not None else Application._last_design)

    def _new_temp_document(self):
        fake = self._user_design.fake if self._user_design is not None else FakeState()
        record = {"closed": False, "saved": None, "bodies_alive": 0}
        fake.temp_docs.append(record)
        from . import fusion
        design = fusion.Design(fake, temp=True, record=record)
        doc = Document(design, "Untitled", False, True, app=self, record=record)
        self._docs.append(doc)
        self._active = doc
        return doc

    def _drop(self, doc):
        self._docs.remove(doc)
        user = self._user_design.parentDocument if self._user_design is not None else None
        self._active = user if user in self._docs else (self._docs[-1] if self._docs else None)
