
// MatchToolDlg.h: 標頭檔
//
#include <opencv2/opencv.hpp>
#ifdef OPENCV_4X
#include <opencv2/highgui/highgui_c.h>
#include <opencv2/imgproc/imgproc_c.h>
#include <opencv2/imgproc/types_c.h>
#endif
using namespace cv;
using namespace std;
#pragma once

// 四套算法都在 match 命名空间下：
//   ncc/ncc_model.h       NCC（归一化互相关，来自 Fastest_Image_Pattern_Matching）
//   shape_model.h         形状匹配（Linemod）
//   vision/src/matching/shapeMatch.h   create/find_shape_model 的复现（普通 / scaled / aniso）
//   vision/src/matching/nccMatch.h     create/find_ncc_model 的复现
// 界面用下拉框在四者之间切换，结果统一成 match::NccMatch 后走同一套显示逻辑。
//
// 匹配族的两份头文件指向 vision/src/matching/：界面从 vision 的构建树编译
// （build_matchtool.bat → vision/build-mfc 的 match_tool 目标），用的是 vision
// 里那一份源码；根目录 matching/ 只是历史副本，改算法请改 vision/src/matching/。
#include "../ncc/ncc_types.h"
#include "../ncc/ncc_geometry.h"
#include "../ncc/ncc_model.h"
#include "../shape_model.h"
#include "../vision/src/matching/shapeMatch.h"
#include "../vision/src/matching/nccMatch.h"

// CMatchToolDlg 對話方塊
class CMatchToolDlg : public CDialogEx
{
// 建構
public:
	CMatchToolDlg(CWnd* pParent = nullptr);	// 標準建構函式

// 對話方塊資料
#ifdef AFX_DESIGN_TIME
	enum { IDD = IDD_MATCHTOOL_DIALOG };
#endif

	protected:
	virtual void DoDataExchange(CDataExchange* pDX);	// DDX/DDV 支援


// 程式碼實作
protected:
	HICON m_hIcon;

	// 產生的訊息對應函式
	virtual BOOL OnInitDialog();
	afx_msg void OnPaint();
	afx_msg HCURSOR OnQueryDragIcon();
	DECLARE_MESSAGE_MAP()
public:
	int m_iMaxPos;
	double m_dMaxOverlap;
	double m_dScore;
	double m_dToleranceAngle;
	int m_iMinReduceArea;
	int m_iMessageCount;
	afx_msg void OnLoadSrc ();
private:
	CMenu m_Menu;
private:
	cv::Mat m_matSrc;
	cv::Mat m_matDst;
	void RefreshSrcView ();
	void RefreshDstView (bool bLearn = true);
	double m_dSrcScale;
	double m_dDstScale;
	// ---- 模板视图缩放/平移 ----
	// 滚轮在模板区域上时缩放模板视图（其它位置仍然缩放原图）。
	// m_ptDstOrigin 是当前可见区域左上角对应的模板图像坐标；
	// 放大后可左键拖动平移（涂刷模式下左键仍用于刷 mask）。
	double m_dDstFitScale = 1.0;      // 完整显示模板时的比例（滚轮缩放下限）
	cv::Point2d m_ptDstOrigin;        // 可见区域左上角（图像坐标）
	bool m_bDstPanning = false;
	CPoint m_ptDstPanStart;
	cv::Point2d m_ptDstPanOrigin;
	void ZoomDstView (CPoint ptScreen, int zDelta);
	void ClampDstOrigin ();
	CPoint m_ptMouseMove;
	match::NccModelID m_nccModel = match::kInvalidNccModelID;        // NCC 模型句柄
	match::ShapeModelID m_shapeModel = match::kInvalidModelID;  // 形状模型句柄
	Mat m_matInvertedSrc;                // 取反后的搜索图（供调试窗口显示）
	void LearnPattern ();
	BOOL Match ();
	std::vector<match::NccMatch> m_vecSingleTargetData;
	void DrawDashLine (Mat& matDraw, Point ptStart, Point ptEnd, Scalar color1 = Scalar (0, 0, 255), Scalar color2 = Scalar::all (255));
	void DrawMarkCross (Mat& matDraw, int iX, int iY, int iLength, Scalar color, int iThickness);
	LRESULT OnShowMSG (WPARAM wMSGPointer, LPARAM lIsShowTime);
	CString m_strExecureTime;
	void LoadSrc ();
	void LoadDst ();
	BOOL m_bShowResult;
public:
	afx_msg void OnLoadDst ();
	afx_msg void OnDropFiles (HDROP hDropInfo);
	afx_msg void OnMouseMove (UINT nFlags, CPoint point);
	afx_msg void OnBnClickedButtonExecute ();
	// 回车不要关闭对话框（本对话框没有 IDOK 按钮，默认处理会 EndDialog，
	// 表现出来就是"在数值框里按回车程序直接退出"）
	virtual void OnOK ();
	CListCtrl m_listMsg;
	BOOL m_bDebugMode;
	CScrollBar m_vScrollBar;
	CScrollBar m_hScrollBar;
	afx_msg BOOL OnMouseWheel (UINT nFlags, short zDelta, CPoint pt);
	afx_msg void OnHScroll (UINT nSBCode, UINT nPos, CScrollBar* pScrollBar);
	afx_msg void OnVScroll (UINT nSBCode, UINT nPos, CScrollBar* pScrollBar);
	//縮放
	int m_iScaleTimes;
	double m_dNewScale;
	CStatusBar m_statusBar;
	//
	BOOL bInitial;
	int m_iDlgOrgWidth;
	int m_iDlgOrgHeight;
	int m_iScreenWidth;
	int m_iScreenHeight;
	float m_fMaxScaleX;
	float m_fMaxScaleY;
	CList<CRect, CRect> m_listRect;
	afx_msg void OnSize (UINT nType, int cx, int cy);
	CStatic m_staticMaxPos;
	CFont m_font;
	afx_msg HBRUSH OnCtlColor (CDC* pDC, CWnd* pWnd, UINT nCtlColor);
	CButton m_ckOutputROI;

	//輸出ROI
	void OutputRoi (const match::NccMatch& res);

	// 算法切换：0 = NCC，1 = 形状匹配（Linemod），2 = shapeMatch，3 = nccMatch
	int m_iAlgo = 0;
	CComboBox m_cbAlgo;
	CStatic m_stAlgo;        // "Algorithm:" 标签（与下拉框一起动态建立）
	afx_msg void OnCbnSelchangeComboAlgo ();
	CString m_strAlgoHint;   // 状态栏里显示当前算法
	CString AlgoName () const;

	// shapeMatch 模型（值对象；参数签名没变时 Execute 直接复用）
	match::shapeMatch::ShapeModel m_shapeMatchModel;
	int m_iShapeMatchLevelsUsed = 0;
	double m_dShapeMatchLearnMs = -1.0;
	BOOL TrainShapeMatchModel (bool bForce = false);

	// nccMatch 模型（学习后复用；模板/mask/metric 变化时重建）
	match::nccMatch::NccModel m_nccMatchModel;
	int m_iNccMatchLevelsUsed = 0;
	double m_dNccMatchLearnMs = -1.0;
	BOOL TrainNccMatchModel (bool bForce = false);

	// ---- Shape 建模参数（右侧新增一列，控件全部动态建立）----
	// 这几个参数是**烘进模型里**的，改了必须重建模型才生效。
	// 现在不再每次 Execute 都重建：Train* 函数用参数签名比对，没变就直接复用；
	// 参数变了会自动重建，点 "Create Template" 也会强制重建并显示特征点。
	// 只在 Shape 模式下有效，切到 NCC 时这些控件会置灰。
	int m_iShapeLevels;          // 金字塔层数，0 = 自动
	double m_dShapeStepDeg;      // 角度步长（度），0 = 自动
	double m_dShapeContrast;     // Contrast，0 = 自动
	double m_dShapeMinContrast;  // MinContrast，<0 = 自动（HALCON: 2.5×噪声），>=0 字面值
	int m_iShapeReduction;       // 抽稀档位：0=auto 1=none 2=low 3=medium 4=high
	int m_iShapeSearchLevels;    // 查找时用的金字塔层数，0 = 全部
	CButton m_grpShape;              // "Shape Model" 分组框
	CStatic m_aShapeLabel[6];        // 6 个参数标签
	CEdit m_aShapeEdit[5];           // 5 个编辑框
	CComboBox m_cbShapeReduction;    // Reduction 下拉框
	CButton m_grpSearch;             // "Search" 分组框（SubPixel / Metric）
	CStatic m_stSubPixel;            // SubPixel 标签
	CStatic m_stMetric;              // Metric 标签
	CComboBox m_cbSubPixel;          // none / interpolation / least_squares...
	CComboBox m_cbMetric;            // use_polarity / ignore_global/local
	CFont m_fontCombo;               // 下拉框用的小字号（放得下 least_squares_very_high）
	CString SubPixelMode () const;   // 当前下拉框对应的 HALCON 字符串
	CString MetricMode () const;
	int m_iShapeLevelsUsed;      // 上次建模实际用到的层数（状态栏显示）
	double m_dShapeLearnMs;      // 上次建模耗时 ms，-1 = 还没建过
	void InitShapeParamControls ();
	void SetShapeParamLabels ();
	void UpdateAlgoEnabledState ();   // 按当前算法置灰另一侧的参数控件
	afx_msg void OnCbnSelchangeComboMetric ();
	BOOL TrainShapeModel (bool bForce = false);
	int ReadIntEdit (UINT nID, int nDefault);
	double ReadDoubleEdit (UINT nID, double dDefault);

	// ---- Scale 搜索参数（只对 shapeMatch 有效）----
	// 0 = 不搜尺度，1 = 各向同性（CreateScaledShapeModel），
	// 2 = 行/列独立（CreateAnisoShapeModel）。
	// 这些范围同时用于建模和查找：HALCON 的 find_*_shape_model 只能查模型
	// 创建时登记过的尺度。
	int m_iScaleMode = 0;
	double m_dScaleMin = 0.8, m_dScaleMax = 1.2, m_dScaleStep = 0.1;
	double m_dScaleRowMin = 0.9, m_dScaleRowMax = 1.1, m_dScaleRowStep = 0.1;
	double m_dScaleColMin = 0.9, m_dScaleColMax = 1.1, m_dScaleColStep = 0.1;
	CButton m_grpScale;              // "Scale Search" 分组框
	CStatic m_aScaleLabel[10];       // "Scale:" + S/R/C 各 3 个标签
	CEdit m_aScaleEdit[9];           // S/R/C 各 3 个编辑框
	CComboBox m_cbScaleMode;         // None / Scaled / Aniso
	void InitScaleParamControls ();
	void ReadScaleParams ();
	void UpdateScaleEnabledState ();
	afx_msg void OnCbnSelchangeComboScaleMode ();

	CButton m_ckBitwiseNot;
	afx_msg void OnLvnKeydownListMsg (NMHDR *pNMHDR, LRESULT *pResult);
	CButton m_bSubPixel;

	// ---- 显式创建模板（Create Template 按钮）----
	// 模型参数（层数/步长/对比度/抽稀/尺度/mask...）都烘进模型里，但不需要每次
	// Execute 都重建：各 Train* 函数会按参数签名判断，没变就直接复用。
	// 按钮以 bForce=true 强制重建，并在模板图上叠加本次模型的全部特征点。
	CButton m_btnCreateTemplate;
	bool m_bShowTemplatePoints = false;   // Dst 视图是否叠加模型特征点
	int m_nMaskVersion = 0;               // mask 修改计数（参与模型签名）
	CString m_strSigShapeModel;           // Linemod 模型签名
	CString m_strSigShapeMatchModel;      // shapeMatch 模型签名
	CString m_strSigNccMatchModel;        // nccMatch 模型签名
	CString m_strSigNccModel;             // NCC 模型签名
	afx_msg void OnBnClickedButtonCreateTemplate ();
	BOOL CreateTemplateModel (bool bForce);   // 按当前算法创建/复用模型
	BOOL TrainNccModel (bool bForce = false); // NCC（原 LearnPattern 里的内联代码）
	void DrawTemplateFeaturePoints (cv::Mat& matDraw, double dScale);

	afx_msg void OnBnClickedButtonChangeToleranceMode ();
	BOOL m_bToleranceRange;
	double m_dTolerance1;
	double m_dTolerance2;
	double m_dTolerance3;
	double m_dTolerance4;
	bool m_bStopLayer1;//FastMode

	void PumpMessages ();
	CComboBox m_cbLanSelect;


	void ChangeLanguage (CString strLan);
	CString m_strLanIndex;
	CString m_strLanScore;
	CString m_strLanAngle;
	CString m_strLanPosX;
	CString m_strLanPosY;
	CString m_strLanExecutionTime;
	CString m_strLanSourceImageSize;
	CString m_strLanDstImageSize;
	CString m_strLanPixelPos;
	afx_msg void OnCbnSelchangeComboLan ();
	CButton m_ckSIMD;
	CString m_strTotalNum;

	// ---- 模板 mask / ROI 编辑 ----
	// 二值 mask，与 m_matDst 同尺寸；空 = 全 1。模型创建时转 RLE。
	cv::Mat m_matMask;
	bool m_bRoiMode = false;       // 下一步在 Src 上拖矩形
	bool m_bBrushMode = false;     // 下一步在 Dst 上涂刷
	bool m_bPainting = false;
	CPoint m_ptRoiStart;
	CPoint m_ptRoiEnd;
	CRect m_rcRoiRubber;         // 当前 GDI 橡皮筋框（XOR 绘制）
	bool m_bRoiRubber = false;
	CTabCtrl m_tabParam;         // Basic / Shape / Scale / Mask 参数分页
	std::vector<HWND> m_pageBasic, m_pageShape, m_pageScale, m_pageMask;
	CButton m_btnDrawRoi;
	CButton m_btnMaskBrush;
	CButton m_btnMaskApply;
	CButton m_btnMaskClear;
	CButton m_ckMaskErase;
	CStatic m_stBrush;
	CEdit m_editBrushSize;

	void InitParamTabs ();
	void ShowParamPage (int page);
	void UpdateMaskControls ();
	afx_msg void OnTcnSelchangeTabParam (NMHDR* pNMHDR, LRESULT* pResult);
	void ResetMaskFull ();
	void CropTemplateFromRoi (const cv::Rect& rect);
	int BrushRadius ();
	afx_msg void OnBnClickedDrawRoi ();
	afx_msg void OnBnClickedMaskBrush ();
	afx_msg void OnBnClickedMaskApply ();
	afx_msg void OnBnClickedMaskClear ();

	// OpenCV 鼠标回调转到这里（回调是自由函数，不能直接碰 private 成员）。
	void OnSrcViewMouse (int event, int x, int y);
	void OnDstViewMouse (int event, int x, int y);
	void UpdateRoiRubber (const CRect* rc);
	void RefreshDstViewForMask () { RefreshDstView (false); }
};
