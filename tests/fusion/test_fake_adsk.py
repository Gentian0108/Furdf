import math

import pytest
from fakes.adsk import build, core, fusion
from fakes.adsk.samples import demo, five
from furdf.core import meshfmt

MM = fusion.DistanceUnits.MillimeterDistanceUnits
DIRECT = fusion.DesignTypes.DirectDesignType
DESIGN_DOC = core.DocumentTypes.FusionDesignDocumentType


def first_body(design):
    return design.rootComponent.occurrences.item(0).component.bRepBodies.item(0)


def body_of(design, key):
    return next(o.component for o in design.rootComponent.allOccurrences if o.component.id == key).bRepBodies.item(0)


def temp_design(app):
    doc = app.documents.add(DESIGN_DOC)
    return doc, fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))


def stl_options(manager, body, path, unit=MM):
    opts = manager.createSTLExportOptions(body, str(path))
    opts.isBinaryFormat = True
    opts.sendToPrintUtility = False
    opts.unitType = unit
    return opts


def chord_mm(path):
    """参考圆柱 STL（mm，轴沿 z）的弦高：底面圆周上相邻两个顶点的中点离轴多远。"""
    recs = meshfmt.read_stl(path)
    verts = set()
    for t in meshfmt.REC.iter_unpack(recs):
        for k in (3, 6, 9):
            verts.add((round(t[k], 5), round(t[k + 1], 5), round(t[k + 2], 5)))
    zmin = min(v[2] for v in verts)
    ring = sorted((v for v in verts if v[2] == zmin and math.hypot(v[0], v[1]) > 1), key=lambda v: math.atan2(v[1], v[0]))
    (x0, y0, _), (x1, y1, _) = ring[0], ring[1]
    return math.hypot(x0, y0) - math.hypot((x0 + x1) / 2, (y0 + y1) / 2)


def test_units_are_cm_inside():
    design = build.design_from_dict(demo())
    occ = design.rootComponent.occurrences.item(0)
    assert (occ.name, occ.component.name, occ.component.id, occ.component.revisionId) == ("支架:1", "支架", "k1", "r1")
    m = occ.transform2
    assert (m.getCell(0, 3), m.getCell(2, 3)) == (10.0, 5.0)
    assert (m.getCell(0, 1), m.getCell(1, 0)) == (-1.0, 1.0)
    body = first_body(design)
    top = body.boundingBox.maxPoint
    assert (top.x, top.y, top.z) == (1.0, 2.0, 3.0)
    faces = list(body.faces)
    cyl = next(f for f in faces if core.Cylinder.cast(f.geometry))
    assert cyl.geometry.radius == 0.5 and cyl.area == pytest.approx(9.424778)
    rng = cyl.evaluator.parametricRange()
    assert (rng.minPoint.y, rng.maxPoint.y) == (0.0, 3.0)
    zs = [e.startVertex.geometry.z for e in cyl.edges] + [e.endVertex.geometry.z for e in cyl.edges]
    assert (min(zs), max(zs)) == (0.0, 3.0)
    plane = next(f for f in faces if core.Plane.cast(f.geometry))
    c = plane.centroid
    assert plane.area == 2.0 and (c.x, c.y, c.z) == (0.5, 1.0, 0.0)


def test_export_writes_real_stl_in_requested_unit(fake_adsk, tmp_path):
    design = build.design_from_dict(demo())
    app = fake_adsk(design)
    doc, tdesign = temp_design(app)
    tdesign.designType = DIRECT
    tdesign.fusionUnitsManager.distanceDisplayUnits = MM
    body = tdesign.rootComponent.bRepBodies.add(fusion.TemporaryBRepManager.get().copy(first_body(design)))
    path = tmp_path / "工作 目录" / "a.stl"
    path.parent.mkdir()
    opts = stl_options(tdesign.exportManager, body, path)
    opts.surfaceDeviation = 0.02
    assert opts.meshRefinement == fusion.MeshRefinementSettings.MeshRefinementCustom
    assert tdesign.exportManager.execute(opts) is True
    assert path.stat().st_size == 84 + 50 * 12
    recs = meshfmt.read_stl(path)
    assert meshfmt.stl_tri_count(recs) == 12 and meshfmt.stl_bbox(recs) == ((0.0, 0.0, 0.0), (10.0, 20.0, 30.0))
    assert design.fake.calls == [{"key": "k1", "body": 0, "geometry": "temp_copy", "filename": str(path), "unitType": MM, "surfaceDeviation": 0.02,
                                  "docUnit": MM, "meshRefinement": fusion.MeshRefinementSettings.MeshRefinementCustom,
                                  "isBinaryFormat": True, "sendToPrintUtility": False}]
    body.deleteMe()
    doc.close(False)
    assert design.fake.temp_docs == [{"closed": True, "saved": False, "bodies_alive": 0}]
    assert app.activeDocument is design.parentDocument


def test_crash_on_kth_export_and_fail_bodies(tmp_path):
    design = build.design_from_dict(demo()); design.fake.crash_on = 2; em = design.exportManager
    go = lambda name: em.execute(em.createSTLExportOptions(first_body(design), str(tmp_path / name)))
    assert go("1.stl") is True
    with pytest.raises(build.FakeCrash):
        go("2.stl")
    assert not (tmp_path / "2.stl").exists()
    design.fake.crash_on = None; design.fake.fail_bodies = {("k1", 0)}
    assert go("3.stl") is False and not (tmp_path / "3.stl").exists()


def test_model_objects_are_read_only_and_strict(fake_adsk):
    design = build.design_from_dict(demo())
    app = fake_adsk(design)
    occ = design.rootComponent.occurrences.item(0)
    body = first_body(design)
    with pytest.raises(build.FakeReadOnlyError):
        occ.isLightBulbOn = False
    with pytest.raises(build.FakeReadOnlyError):
        body.isLightBulbOn = False
    with pytest.raises(AttributeError):
        occ.boundingBox
    with pytest.raises(build.FakeReadOnlyError):
        design.designType = DIRECT
    with pytest.raises(build.FakeReadOnlyError):
        design.fusionUnitsManager.distanceDisplayUnits = MM
    with pytest.raises(build.FakeReadOnlyError):
        design.rootComponent.bRepBodies.add(fusion.TemporaryBRepManager.get().copy(body))
    with pytest.raises(build.FakeReadOnlyError):
        body.deleteMe()
    with pytest.raises(AttributeError):
        occ.noSuchName = 1
    # 临时文档的设计里这些全都允许
    _doc, tdesign = temp_design(app)
    assert tdesign.is_temp and not design.is_temp
    tdesign.designType = DIRECT
    tdesign.fusionUnitsManager.distanceDisplayUnits = fusion.DistanceUnits.CentimeterDistanceUnits
    added = tdesign.rootComponent.bRepBodies.add(fusion.TemporaryBRepManager.get().copy(body))
    added.isLightBulbOn = False
    assert added.isLightBulbOn is False
    assert added.deleteMe() is True
    opts = tdesign.exportManager.createSTLExportOptions(added, "x.stl")
    with pytest.raises(AttributeError):
        opts.isIncludingInvisibleBodies = True  # 真接口里有，但对隐藏实体无效，假对象故意不给


def test_documents():
    d = build.design_from_dict(demo(), saved=False, dirty=True)
    doc = d.parentDocument
    assert (doc.isSaved, doc.isModified) == (False, True) and doc.dataFile is None
    doc = build.design_from_dict(demo()).parentDocument
    assert (doc.name, doc.dataFile.id, doc.dataFile.versionNumber) == ("demo", "urn:fake:1", 12)


def test_scripted_ui_and_fixture(fake_adsk):
    design = build.design_from_dict(demo())
    ui = core.UserInterface(answers=[core.DialogResults.DialogNo], files=[None], folders=["/tmp/工作 目录"], cancel_when=lambda pd: pd.sets >= 2)
    app = fake_adsk(design, ui)
    import adsk.core
    import adsk.fusion
    assert adsk.core.Application.get() is app
    product = app.activeProduct
    assert adsk.fusion.Design.cast(product) is product and adsk.fusion.Design.cast(None) is None
    assert app.activeDocument is product.parentDocument
    adsk.doEvents()
    assert ui.messageBox("问", "Furdf", adsk.core.MessageBoxButtonTypes.YesNoCancelButtonType) == adsk.core.DialogResults.DialogNo
    assert ui.messageBox("说") == adsk.core.DialogResults.DialogOK
    assert [b["text"] for b in ui.boxes] == ["问", "说"]
    with pytest.raises(AssertionError):
        ui.messageBox("再问", "Furdf", adsk.core.MessageBoxButtonTypes.YesNoCancelButtonType)
    assert ui.createFileDialog().showOpen() == adsk.core.DialogResults.DialogCancel
    fd = ui.createFolderDialog()
    assert fd.showDialog() == adsk.core.DialogResults.DialogOK and fd.folder == "/tmp/工作 目录"
    pd = ui.createProgressDialog()
    pd.show("标题", "说明", 0, 10)
    pd.progressValue = 1
    assert pd.wasCancelled is False
    pd.progressValue = 2
    assert pd.wasCancelled is False                      # 没开取消按钮，cancel_when 不起作用
    pd.isCancelButtonShown = True
    pd.progressValue = 2
    assert pd.wasCancelled is True and pd.title == "标题"
    # 严格：不在 API_SURFACE 里的名字，读写都抛 AttributeError（对话框、进度框、几何值都一样）
    for obj, bad in ((ui, "noSuch"), (ui.createFileDialog(), "caption"), (fd, "directory"), (pd, "cancelText"),
                     (core.Point3D.create(1, 2, 3), "w"), (core.Cylinder(core.Point3D(), core.Vector3D(), 1.0), "height")):
        with pytest.raises(AttributeError):
            setattr(obj, bad, 1)
        with pytest.raises(AttributeError):
            getattr(obj, bad)
    assert core.Cylinder(core.Point3D(), core.Vector3D(), 2.0).radius == 2.0


def test_temp_document_and_copy(fake_adsk, tmp_path):
    design = build.design_from_dict(five())
    app = fake_adsk(design)
    fake = design.fake
    assert app.documents.count == 1
    doc, tdesign = temp_design(app)
    assert app.documents.count == 2 and app.activeDocument is doc and app.activeDocument is not design.parentDocument
    assert tdesign.designType == fusion.DesignTypes.ParametricDesignType
    assert tdesign.fusionUnitsManager.distanceDisplayUnits == MM
    mgr = fusion.TemporaryBRepManager.get()
    hidden = body_of(design, "k3")
    assert hidden.isLightBulbOn is False
    copy = mgr.copy(hidden)
    assert copy.isLightBulbOn is True
    with pytest.raises(Exception):
        tdesign.rootComponent.bRepBodies.add(copy)  # 参数化设计不让加
    tdesign.designType = DIRECT
    added = tdesign.rootComponent.bRepBodies.add(copy)
    path = tmp_path / "copy.stl"
    assert tdesign.exportManager.execute(stl_options(tdesign.exportManager, added, path)) is True
    assert path.stat().st_size == 84 + 50 * 12 and fake.calls[-1]["geometry"] == "temp_copy" and fake.calls[-1]["key"] == "k3"
    direct = tmp_path / "direct.stl"
    assert design.exportManager.execute(stl_options(design.exportManager, hidden, direct)) is True
    assert direct.stat().st_size == 0 and fake.calls[-1]["geometry"] == "native_body"
    n = len(fake.calls)
    with pytest.raises(Exception):
        design.exportManager.execute(stl_options(design.exportManager, added, tmp_path / "w1.stl"))
    with pytest.raises(Exception):
        tdesign.exportManager.execute(stl_options(tdesign.exportManager, hidden, tmp_path / "w2.stl"))
    assert len(fake.calls) == n
    # 参考圆柱：自定义精度 0.02 mm（毫米文档）→ 弦高不超过 0.02 mm；无视精度时写 105 段、弦高 0.02238 mm
    cyl = tdesign.rootComponent.bRepBodies.add(mgr.createCylinderOrCone(core.Point3D.create(0, 0, 0), 5.0, core.Point3D.create(0, 0, 10), 5.0))
    assert fake.max_bodies_alive == 2
    fine = tmp_path / "fine.stl"
    opts = stl_options(tdesign.exportManager, cyl, fine)
    opts.surfaceDeviation = 0.02
    assert tdesign.exportManager.execute(opts) is True
    assert chord_mm(fine) <= 0.02
    fake.stl_ignore_deviation = True
    coarse = tmp_path / "coarse.stl"
    opts = stl_options(tdesign.exportManager, cyl, coarse)
    opts.surfaceDeviation = 0.02
    assert tdesign.exportManager.execute(opts) is True
    assert meshfmt.stl_tri_count(meshfmt.read_stl(coarse)) == 4 * 105 and chord_mm(coarse) == pytest.approx(0.02238, abs=1e-4)
    assert len(fake.warmup_calls) == 2 and len(fake.calls) == n  # 参考圆柱的导出只进 warmup_calls
    added.deleteMe()
    cyl.deleteMe()
    doc.close(False)
    assert fake.temp_docs == [{"closed": True, "saved": False, "bodies_alive": 0}]
    assert app.documents.count == 1 and app.activeDocument is design.parentDocument


def test_every_fake_name_exists_in_the_real_api():
    api = build.real_api_dir()
    if api is None:
        pytest.skip("本机没有装 Fusion，没有真接口定义文件可对")
    assert build.missing_in_real_api(api) == []
