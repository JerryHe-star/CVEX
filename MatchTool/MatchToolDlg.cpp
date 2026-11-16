
// MatchToolDlg.cpp: 實作檔案
//

#include "pch.h"
#include "framework.h"
#include "MatchTool.h"
#include "MatchToolDlg.h"
#include <chrono>
#include <cstdlib>    // wcstol / wcstod
#include <cwchar>
#include "afxdialogex.h"

#ifdef _DEBUG
//#define new DEBUG_NEW
#endif

#define VISION_TOLERANCE 0.0000001
#define D2R (CV_PI / 180.0)
#define R2D (180.0 / CV_PI)
#define MATCH_CANDIDATE_NUM 5

#define SUBITEM_INDEX 0
#define SUBITEM_SCORE 1
#define SUBITEM_ANGLE 2
#define SUBITEM_POS_X 3
#define SUBITEM_POS_Y 4
#define SUBITEM_SCALE_R 5
#define SUBITEM_SCALE_C 6

#define MAX_SCALE_TIMES 10
#define MIN_SCALE_TIMES 0
#define SCALE_RATIO 1.25

#define FONT_SIZE 115
// 動態建立的演算法下拉框（不在 .rc 裡註冊，ID 取一個未被佔用的值）
#ifndef IDC_COMBO_ALGO
#define IDC_COMBO_ALGO 1040
#endif
// Shape 建模參數控制項：同樣動態建立（見 InitShapeParamControls）。
// 沿用上面的做法，不註冊進 resource.h —— 那個檔的 _APS_NEXT_CONTROL_VALUE
// 是 1036，直接寫 1050 起可以避開和其他 ID 撞號。
#ifndef IDC_GROUP_SHAPE
#define IDC_GROUP_SHAPE               1050
#define IDC_STATIC_SHAPE_LEVELS       1051
#define IDC_EDIT_SHAPE_LEVELS         1052
#define IDC_STATIC_SHAPE_STEP         1053
#define IDC_EDIT_SHAPE_STEP           1054
#define IDC_STATIC_SHAPE_CONTRAST     1055
#define IDC_EDIT_SHAPE_CONTRAST       1056
#define IDC_STATIC_SHAPE_REDUCTION    1057
#define IDC_COMBO_SHAPE_REDUCTION     1058
#define IDC_STATIC_SHAPE_SEARCHLEVEL  1059
#define IDC_EDIT_SHAPE_SEARCHLEVEL    1060
#define IDC_STATIC_SHAPE_MINCONTRAST  1041
#define IDC_EDIT_SHAPE_MINCONTRAST    1042
#endif

// CMatchToolDlg 對話方塊
Mat Read_TCHAR (TCHAR* pTChar)
{
	CString cstr;
	cstr.Format (L"%s", pTChar);

	FILE* f = NULL;
	_tfopen_s (&f, cstr, _T ("rb"));
	if (!f)
		return Mat ();
	fseek (f, 0, SEEK_END);
	size_t buffer_size = ftell (f);
	fseek (f, 0, SEEK_SET);

	std::vector<char> buffer (buffer_size);
	fread (&buffer[0], sizeof (char), buffer_size, f);
	fclose (f);

	Mat mat = imdecode (buffer, IMREAD_GRAYSCALE);

	return mat;
}

void MouseCall (int event, int x, int y, int flag, void* pUserData);
void DstMouseCall (int event, int x, int y, int flag, void* pUserData);
bool GetExeDir (_TCHAR* psz);    // 定義在檔案後段，前面就要用到
const Scalar colorWaterBlue (230, 255, 102);
const Scalar colorBlue (255, 0, 0);
const Scalar colorYellow (0, 255, 255);
const Scalar colorRed (0, 0, 255);
const Scalar colorBlack (0, 0, 0);
const Scalar colorGray (200, 200, 200);
const Scalar colorSystem (240, 240, 240);
const Scalar colorGreen (0, 255, 0);
const Scalar colorWhite (255, 255, 255);
const Scalar colorPurple (214, 112, 218);
const Scalar colorGoldenrod (15, 185, 255);

CMatchToolDlg::CMatchToolDlg(CWnd* pParent /*=nullptr*/)
	: CDialogEx(IDD_MATCHTOOL_DIALOG, pParent)
	, m_iMaxPos (200)
	, m_dMaxOverlap (0.5)
	, m_dScore (0.5)
	, m_dToleranceAngle (0)
	, m_iMinReduceArea (256)
	, m_bDebugMode (FALSE)
	// 双区间默认覆盖整圈：[-180, 0] 与 [0, 180]，避免 0° 邻域被切成两段后
	// 两边各报一次；整圈范围内由跨区间 NMS 去重。
	, m_dTolerance1 (-180)
	, m_dTolerance2 (0)
	, m_dTolerance3 (0)
	, m_dTolerance4 (180)
	, m_iShapeLevels (0)
	// 0 = auto（HALCON 的 2/R_max，Dst10 约 4.8°）。填 1 会让 360° 搜索的
	// 顶层角度数从 ~76 涨到 360，耗时约 3 倍，通常没有必要。
	, m_dShapeStepDeg (0.0)
	, m_dShapeContrast (0.0)
	, m_dShapeMinContrast (-1.0)
	, m_iShapeReduction (0)
	, m_iShapeSearchLevels (0)
	, m_iShapeLevelsUsed (0)
	, m_dShapeLearnMs (-1.0)
	, m_bStopLayer1(false)
	, m_strTotalNum (_T (""))
{
	m_hIcon = AfxGetApp()->LoadIcon(IDR_MAINFRAME);
	m_dDstScale = 1;
	m_dSrcScale = 1;
	m_iScaleTimes = 0;
	m_dNewScale = 1;
	m_bShowResult = FALSE;
	bInitial = FALSE;
	// 默认直接使用双区间 [-180,0] + [0,180]：启动后两个角度段都参与查找。
	m_bToleranceRange = TRUE;
}

void CMatchToolDlg::DoDataExchange(CDataExchange* pDX)
{
	CDialogEx::DoDataExchange (pDX);
	DDX_Text (pDX, IDC_EDIT_MAX_POS, m_iMaxPos);
	// 0 = 不限制（HALCON NumMatches=0 的语义），上限放到 99999；
	// 具体算法内部可能还有自己的上限（如 NCC 内核固定 200）。
	DDV_MinMaxInt (pDX, m_iMaxPos, 0, 99999);
	DDX_Text (pDX, IDC_EDIT_MAX_OVERLAP, m_dMaxOverlap);
	DDV_MinMaxDouble (pDX, m_dMaxOverlap, 0, 1.0);
	DDX_Text (pDX, IDC_EDIT_SCORE, m_dScore);
	DDV_MinMaxDouble (pDX, m_dScore, 0, 1);
	DDX_Text (pDX, IDC_EDIT_TOLERANCE_ANGLE, m_dToleranceAngle);
	DDV_MinMaxDouble (pDX, m_dToleranceAngle, 0, 180);
	DDX_Text (pDX, IDC_EDIT_MIN_REDUCE_AREA, m_iMinReduceArea);
	DDV_MinMaxInt (pDX, m_iMinReduceArea, 64, 2048);
	DDX_Control (pDX, IDC_LIST_MSG, m_listMsg);
	DDX_Check (pDX, IDC_CHECK_DEBUG, m_bDebugMode);
	DDX_Control (pDX, IDC_SCROLLBAR_V, m_vScrollBar);
	DDX_Control (pDX, IDC_SCROLLBAR_H, m_hScrollBar);
	DDX_Control (pDX, IDC_STATIC_MAX_POS, m_staticMaxPos);
	DDX_Control (pDX, IDC_CHECK_OUTPUT_ROI, m_ckOutputROI);
	DDX_Control (pDX, IDC_CHECK_BITWISE_NOT, m_ckBitwiseNot);
	DDX_Control (pDX, IDC_CHECK_SUBPIXEL, m_bSubPixel);
	DDX_Text (pDX, IDC_EDIT_TOLERANCE1, m_dTolerance1);
	DDX_Text (pDX, IDC_EDIT_TOLERANCE2, m_dTolerance2);
	DDX_Text (pDX, IDC_EDIT_TOLERANCE3, m_dTolerance3);
	DDX_Text (pDX, IDC_EDIT_TOLERANCE4, m_dTolerance4);
	DDX_Control (pDX, IDC_COMBO_LAN, m_cbLanSelect);
	DDX_Control (pDX, IDC_CHECK_SIMD, m_ckSIMD);
	DDX_Text (pDX, IDC_STATIC_NUM_SHOW, m_strTotalNum);
}

BEGIN_MESSAGE_MAP(CMatchToolDlg, CDialogEx)
	ON_WM_PAINT()
	ON_WM_QUERYDRAGICON()
	ON_COMMAND (ID_LOAD_SRC, &CMatchToolDlg::OnLoadSrc)
	ON_COMMAND (ID_LOAD_DST, &CMatchToolDlg::OnLoadDst)
	ON_WM_DROPFILES ()
	ON_WM_MOUSEMOVE ()
	ON_BN_CLICKED (IDC_BUTTON_EXECUTE, &CMatchToolDlg::OnBnClickedButtonExecute)
	ON_BN_CLICKED (IDC_BTN_CREATE_TEMPLATE, &CMatchToolDlg::OnBnClickedButtonCreateTemplate)
	ON_WM_MOUSEWHEEL ()
	ON_WM_HSCROLL ()
	ON_WM_VSCROLL ()
	ON_WM_SIZE ()
	ON_WM_CTLCOLOR ()
	ON_NOTIFY (LVN_KEYDOWN, IDC_LIST_MSG, &CMatchToolDlg::OnLvnKeydownListMsg)
	ON_WM_SETCURSOR ()
	ON_WM_LBUTTONDOWN ()
	ON_BN_CLICKED (IDC_BUTTON_CHANGE_TOLERANCE_MODE, &CMatchToolDlg::OnBnClickedButtonChangeToleranceMode)
	ON_CBN_SELCHANGE (IDC_COMBO_LAN, &CMatchToolDlg::OnCbnSelchangeComboLan)
	ON_CBN_SELCHANGE (IDC_COMBO_ALGO, &CMatchToolDlg::OnCbnSelchangeComboAlgo)
	ON_CBN_SELCHANGE (IDC_COMBO_SCALE_MODE, &CMatchToolDlg::OnCbnSelchangeComboScaleMode)
	ON_CBN_SELCHANGE (IDC_COMBO_METRIC, &CMatchToolDlg::OnCbnSelchangeComboMetric)
	ON_BN_CLICKED (IDC_BTN_DRAW_ROI, &CMatchToolDlg::OnBnClickedDrawRoi)
	ON_BN_CLICKED (IDC_BTN_MASK_BRUSH, &CMatchToolDlg::OnBnClickedMaskBrush)
	ON_BN_CLICKED (IDC_BTN_MASK_APPLY, &CMatchToolDlg::OnBnClickedMaskApply)
	ON_BN_CLICKED (IDC_BTN_MASK_CLEAR, &CMatchToolDlg::OnBnClickedMaskClear)
	ON_NOTIFY (TCN_SELCHANGE, IDC_TAB_PARAM, &CMatchToolDlg::OnTcnSelchangeTabParam)
END_MESSAGE_MAP()


// CMatchToolDlg 訊息處理常式

BOOL CMatchToolDlg::OnInitDialog()
{
	CDialogEx::OnInitDialog();
	// 設定此對話方塊的圖示。當應用程式的主視窗不是對話方塊時，
	// 框架會自動從事此作業
	SetIcon(m_hIcon, TRUE);			// 設定大圖示
	SetIcon(m_hIcon, FALSE);		// 設定小圖示
	// 目标数量上限放开到 99999 后，.rc 里 21 个对话框单位宽放不下 5 位数：
	// 向左加宽 12、右边界再外扩 2。必须在下面记录控件坐标的循环之前改，
	// 否则 OnSize 会按旧宽度把它缩回去。
	if (CWnd* pMaxPos = GetDlgItem (IDC_EDIT_MAX_POS))
	{
		CRect rcEdit;
		pMaxPos->GetWindowRect (&rcEdit);
		ScreenToClient (&rcEdit);
		pMaxPos->SetWindowPos (nullptr, rcEdit.left - 12, rcEdit.top,
			rcEdit.Width () + 14, rcEdit.Height (), SWP_NOZORDER | SWP_NOACTIVATE);
	}
	// TODO: 在此加入額外的初始設定

	namedWindow ("SrcView", WINDOW_AUTOSIZE);
	HWND hWnd = (HWND)cvGetWindowHandle ("SrcView");
	HWND hParent = (HWND)FindWindow (NULL, L"SrcView");
	HWND hOrgParent = ::SetParent (hWnd, GetDlgItem (IDC_STATIC_SRC_VIEW)->m_hWnd);
	::ShowWindow (hOrgParent, SW_HIDE);



	namedWindow ("DstView", WINDOW_AUTOSIZE);
	hWnd = (HWND)cvGetWindowHandle ("DstView");
	hParent = (HWND)FindWindow (NULL, L"DstView");
	hOrgParent = ::SetParent (hWnd, GetDlgItem (IDC_STATIC_DST_VIEW)->m_hWnd);
	::ShowWindow (hOrgParent, SW_HIDE);

	//菜單
	m_Menu.LoadMenuW (IDR_MENU_FILE);
	SetMenu (NULL);
	SetMenu (&m_Menu);
	

	//拖曳檔案
	DragAcceptFiles ();
	//訊息
	m_listMsg.InsertColumn (0, m_strLanIndex, LVCFMT_CENTER, 50);
	m_listMsg.InsertColumn (1, m_strLanScore, LVCFMT_CENTER, 70);
	m_listMsg.InsertColumn (2, m_strLanAngle, LVCFMT_CENTER, 100);
	m_listMsg.InsertColumn (3, m_strLanPosX, LVCFMT_CENTER, 110);
	m_listMsg.InsertColumn (4, m_strLanPosY, LVCFMT_CENTER, 110);
	// 缩放结果：由输出矩形的两条边反算，1.0000 表示未缩放。
	m_listMsg.InsertColumn (SUBITEM_SCALE_R, L"ScaleR", LVCFMT_CENTER, 70);
	m_listMsg.InsertColumn (SUBITEM_SCALE_C, L"ScaleC", LVCFMT_CENTER, 70);

	m_listMsg.SetExtendedStyle (LVS_EX_FULLROWSELECT | LVS_EX_INFOTIP | LVS_EX_GRIDLINES);
	m_iMessageCount = 0;
	//狀態欄
	CRect rect, rectState;
	GetClientRect (rect);
	static UINT indicators[] = {
		IDS_STRING_EXCUTE_TIME,
		IDS_STRING_SRC_SIZE,
		IDS_STRING_DST_SIZE,
		IDS_STRING_POS
	};

	if (!m_statusBar.Create (this) || !m_statusBar.SetIndicators (indicators, sizeof (indicators) / sizeof (UINT)))
	{
		TRACE0 ("Can't create status bar\n");
		return false;
	}
	// 第一格显示耗时。Shape 模式还会带上层数与建模耗时：
	// "执行时间 : 1242 ms  |  Lv 2, learn 12 ms"，所以留到 340px
	m_statusBar.SetPaneInfo (0, indicators[0], SBPS_NOBORDERS, 340);
	m_statusBar.SetPaneInfo (1, indicators[1], SBPS_STRETCH, 200);
	m_statusBar.SetPaneInfo (2, indicators[2], SBPS_STRETCH, 200);
	m_statusBar.SetPaneInfo (3, indicators[3], SBPS_STRETCH, 200);
	m_statusBar.SetPaneText (0, m_strLanExecutionTime);
	m_statusBar.SetPaneText (1, m_strLanSourceImageSize);
	m_statusBar.SetPaneText (2, m_strLanDstImageSize);
	m_statusBar.SetPaneText (3, m_strLanPixelPos);
	m_statusBar.GetClientRect (&rectState);
	m_statusBar.MoveWindow (0, rect.bottom - rectState.Height (), rect.right, rectState.Height ());// 调整状态栏的位置和大小

	RepositionBars (AFX_IDW_CONTROLBAR_FIRST, AFX_IDW_CONTROLBAR_LAST, 0);
	
	//滾輪縮放
		m_hScrollBar.ShowWindow (SW_HIDE);
	m_vScrollBar.ShowWindow (SW_HIDE);
	m_hScrollBar.SetScrollRange (0, 1);
	m_vScrollBar.SetScrollRange (0, 1);
	m_hScrollBar.SetScrollPos (0, 0);
	m_vScrollBar.SetScrollPos (0, 0);
	
	//滑鼠事件
	setMouseCallback ("SrcView", MouseCall, (void*)this);
	setMouseCallback ("DstView", DstMouseCall, (void*)this);
	//視窗縮放
	m_font.CreatePointFont (FONT_SIZE, L"Times New Roman", NULL);
	m_listRect.AddTail (CRect (rect.left, rect.top, rect.Width (), rect.Height () - rectState.Height () * 2));
	CWnd *pWndChild = GetWindow (GW_CHILD);
	while (pWndChild)//依次獲得對話框上控件的坐標，並將全部的控件坐標存儲在鍊錶中
	{
		pWndChild->GetWindowRect (&rect);
		m_listRect.AddTail (&rect); //因為依次將控件坐標添加到鍊錶末尾，因此開頭的坐標是對話框的坐標
		pWndChild->SetFont (&m_font);
		pWndChild = pWndChild->GetNextWindow ();
	} 
	m_hScrollBar.GetWindowRect (&rect);
	m_listRect.AddTail (&rect);
	m_vScrollBar.GetWindowRect (&rect);
	m_listRect.AddTail (&rect);
	m_statusBar.GetWindowRect (&rect);
	m_listRect.AddTail (&rect);
	bInitial = TRUE;
	//字體
	m_staticMaxPos.SetFont (&m_font);
	//比對角度範圍設定：默认双区间 [-180,0] + [0,180]
	GetDlgItem (IDC_EDIT_TOLERANCE1)->EnableWindow (m_bToleranceRange);
	GetDlgItem (IDC_EDIT_TOLERANCE2)->EnableWindow (m_bToleranceRange);
	GetDlgItem (IDC_EDIT_TOLERANCE3)->EnableWindow (m_bToleranceRange);
	GetDlgItem (IDC_EDIT_TOLERANCE4)->EnableWindow (m_bToleranceRange);
	GetDlgItem (IDC_EDIT_TOLERANCE_ANGLE)->EnableWindow (!m_bToleranceRange);
	GetDlgItem (IDC_BUTTON_CHANGE_TOLERANCE_MODE)
		->SetWindowText (m_bToleranceRange ? L"↑" : L"↓");

	//Language
	m_cbLanSelect.AddString (L"Chinese (Tranditional)");
	m_cbLanSelect.AddString (L"Chinese (Simplified)");
	m_cbLanSelect.AddString (L"English");
	m_cbLanSelect.SetCurSel (2);

	//語言
	ChangeLanguage (L"English");

	// 演算法選擇：動態建立，避免改動 UTF-16 的 .rc / .Lang。
	// 位置用對話框單位寫死再換算成畫素（MapDialogRect），
	// 之前按"語言下拉框往上挪兩行"算，正好壓在 Execute 按鈕上（那按鈕在
	// 對話框單位 y=98..123），這裡改成放在 Execute 與 Language 之間的空檔：
	// y=149..163 上方是 Execute(到 123)、下方是 Debug 核取框(從 164 開始)
	{
		CRect rcLabel (445, 151, 489, 161);   // 對話框單位
		MapDialogRect (&rcLabel);
		m_stAlgo.Create (L"Algorithm:", WS_CHILD | WS_VISIBLE | SS_LEFT, rcLabel, this);
		m_stAlgo.SetFont (&m_font);

		CRect rcAlgo (491, 149, 605, 163);   // 對話框單位
		MapDialogRect (&rcAlgo);
		m_cbAlgo.Create (CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP | WS_VISIBLE, rcAlgo,
			this, IDC_COMBO_ALGO);
		// nccMatch 是按 HALCON create/find_ncc_model 反编译复现的 NCC，
		// 与上面的“NCC”（开源 Fastest_Image_Pattern_Matching 内核）并列显示；
		// 默认选中 nccMatch，打开界面即可看到 HALCON 语义的 NCC 结果。
		const bool kShowNccMatchAlgo = true;
		m_cbAlgo.AddString (L"NCC (open source core)");
		m_cbAlgo.AddString (L"Shape (Linemod)");
		m_cbAlgo.AddString (L"shapeMatch");
		if (kShowNccMatchAlgo)
			m_cbAlgo.AddString (L"nccMatch (HALCON)");
		const int nDefaultAlgo = kShowNccMatchAlgo ? 3 : 0;
		m_cbAlgo.SetCurSel (nDefaultAlgo);
		m_cbAlgo.SetFont (&m_font);
		m_iAlgo = nDefaultAlgo;
	}
	// “Create Template” 按鈕：放在 Execute 正下方（.rc 裡 Execute 是 445,98..123）。
	// 模板建好一次後 Execute 直接複用模型，不必每次搜索前重建。
	// 同樣動態建立、不進 m_listRect（理由見下面 InitShapeParamControls 的註解）。
	{
		CRect rcCreate (445, 127, 549, 149);   // 對話框單位
		MapDialogRect (&rcCreate);
		VERIFY (m_btnCreateTemplate.Create (L"Create Template",
			WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
			rcCreate, this, IDC_BTN_CREATE_TEMPLATE));
		m_btnCreateTemplate.SetFont (&m_font);
	}
	// Shape 建模參數列。刻意建在 m_listRect 之後，理由和上面的 Algorithm 下拉框
	// 一樣：OnSize 是按 m_listRect 裡記的原始座標等比縮放的，而它算出來的
	// 比例是「視窗寬 / 客戶區寬」（實測 1.107）—— 會把所有參與縮放的控件
	// 整體往外推 10.7%。既有控件都還在視窗內看不出來，但新增的這一列在最右邊，
	// 一推就衝出邊界。不進 m_listRect 就維持在 .rc 模板的正確位置上。
	// 代價是拖動視窗大小時這一列不跟著跑（Algorithm 下拉框也是這樣）。
	InitShapeParamControls ();
	InitScaleParamControls ();
	InitParamTabs ();

	// SetCurSel 不會觸發 CBN_SELCHANGE，這裡補一次，讓起始狀態
	// （nccMatch (HALCON)）下 Shape / Scale 的參數框就是灰的，而不是
	// 等到用戶切過一次算法才變灰
	UpdateAlgoEnabledState ();
	UpdateScaleEnabledState ();
	//GetDlgItem (IDC_STATIC_MAX_POS)->SetFont (&font);

	return TRUE;  // 傳回 TRUE，除非您對控制項設定焦點
}

// 如果將最小化按鈕加入您的對話方塊，您需要下列的程式碼，
// 以便繪製圖示。對於使用文件/檢視模式的 MFC 應用程式，
// 框架會自動完成此作業。



// 當使用者拖曳最小化視窗時，
// 系統呼叫這個功能取得游標顯示。
HCURSOR CMatchToolDlg::OnQueryDragIcon()
{
	return static_cast<HCURSOR>(m_hIcon);
}



void CMatchToolDlg::OnLoadSrc ()
{
	CString szFilter = L"Image Files(*.bmp;*.jpg;*.png)|*.bmp;*.jpg;*.png|All Files(*.*)|*.*||";

	//以Dialog方式開啟檔案
	CFileDialog fd (true, NULL, NULL, OFN_HIDEREADONLY, szFilter, NULL);

	if (fd.DoModal () == IDOK)  //按下OK
	{
		//開啟檔案成功
		CString szFileName = fd.GetPathName (); //取得開啟檔案的全名(包含路徑)
		
		//USES_CONVERSION;
		//m_matSrc = imread (String (T2A (szFileName.GetBuffer ())), IMREAD_GRAYSCALE);
		m_matSrc = Read_TCHAR (szFileName.GetBuffer ());
		szFileName.ReleaseBuffer ();

		LoadSrc ();
	}
}
void CMatchToolDlg::RefreshSrcView ()
{
	HWND hWnd = (HWND)cvGetWindowHandle ("SrcView");
	if (!hWnd || m_matSrc.empty ())
		return;
	CWnd* pWnd = CWnd::FromHandle (hWnd);
	CDC* dc = pWnd->GetDC ();
	CRect rect;
	//將背景繪製上白色網格
	CBrush brush (HS_DIAGCROSS, RGB (200, 200, 200));
	::GetWindowRect (GetDlgItem (IDC_STATIC_SRC_VIEW)->m_hWnd, rect);
	ScreenToClient (rect);
	//dc->FillRect (CRect (0, 0, rect.Width (), rect.Height ()), &brush);

	Mat matResize, matColorSrc;
	Size size (int (m_dNewScale * m_matSrc.cols), int (m_dNewScale * m_matSrc.rows));
	cvtColor (m_matSrc, matColorSrc, COLOR_GRAY2BGR);
	resize (matColorSrc, matResize, size);
	//縮放
	int iPosX = m_hScrollBar.GetScrollPos ();
	int iPosY = m_vScrollBar.GetScrollPos ();

	int iW = int (m_matSrc.cols * m_dSrcScale), iH = int (m_matSrc.rows * m_dSrcScale);

	Rect rectShow (Point (iPosX, iPosY), Size (iW, iH));
	//縮放
	int iSize = (int)m_vecSingleTargetData.size ();

	

	if (m_bShowResult)
	{
		for (int i = 0; i < iSize; i++)
		{
			const match::NccMatch& resDraw = m_vecSingleTargetData[i];
			Point ptLT (resDraw.corners[0] * m_dNewScale);
			Point ptRT (resDraw.corners[1] * m_dNewScale);
			Point ptRB (resDraw.corners[2] * m_dNewScale);
			Point ptLB (resDraw.corners[3] * m_dNewScale);
			Point ptC (Point2d (resDraw.column, resDraw.row) * m_dNewScale);
			DrawDashLine (matResize, ptLT, ptLB);
			DrawDashLine (matResize, ptLB, ptRB);
			DrawDashLine (matResize, ptRB, ptRT);
			DrawDashLine (matResize, ptRT, ptLT);

			//左上及角落邊框
			Point ptDis1, ptDis2;
			if (m_matDst.cols > m_matDst.rows)
			{
				ptDis1 = (ptLB - ptLT) / 3;
				ptDis2 = (ptRT - ptLT) / 3 * (m_matDst.rows / (float)m_matDst.cols);
			}
			else
			{
				ptDis1 = (ptLB - ptLT) / 3 * (m_matDst.cols / (float)m_matDst.rows);
				ptDis2 = (ptRT - ptLT) / 3;
			}
			line (matResize, ptLT, ptLT + ptDis1 / 2, colorGreen, 1, LINE_AA);
			line (matResize, ptLT, ptLT + ptDis2 / 2, colorGreen, 1, LINE_AA);
			line (matResize, ptRT, ptRT + ptDis1 / 2, colorGreen, 1, LINE_AA);
			line (matResize, ptRT, ptRT - ptDis2 / 2, colorGreen, 1, LINE_AA);
			line (matResize, ptRB, ptRB - ptDis1 / 2, colorGreen, 1, LINE_AA);
			line (matResize, ptRB, ptRB - ptDis2 / 2, colorGreen, 1, LINE_AA);
			line (matResize, ptLB, ptLB - ptDis1 / 2, colorGreen, 1, LINE_AA);
			line (matResize, ptLB, ptLB + ptDis2 / 2, colorGreen, 1, LINE_AA);
			//

			DrawDashLine (matResize, ptLT + ptDis1, ptLT + ptDis2);
			DrawMarkCross (matResize, ptC.x, ptC.y, 5, colorGreen, 1);
			string str = format ("%d", i);
			putText (matResize, str, (ptLT + ptRT) / 2, FONT_HERSHEY_PLAIN, 1, colorGreen);
		}
	}

	resizeWindow ("SrcView", size.width, size.height);
	//if (rectShow.width + rectShow.tl ().x > m_matSrc.cols || rectShow.height + rectShow.tl ().y > m_matSrc.rows)
		//AfxMessageBox (L"1");
	imshow ("SrcView", matResize (rectShow));
	//::ShowWindow ((HWND)cvGetWindowHandle ("SrcView"), SW_SHOW);


	
	
	pWnd->ReleaseDC (dc);


}
void CMatchToolDlg::RefreshDstView (bool bLearn)
{
	HWND hWnd = (HWND)cvGetWindowHandle ("DstView");
	if (!hWnd || m_matDst.empty ())
	{
		return;
	}
	CWnd* pWnd = CWnd::FromHandle (hWnd);
	CDC* dc = pWnd->GetDC ();
	CRect rect;
	//將背景繪製上白色網格
	CBrush brush (HS_DIAGCROSS, RGB (200, 200, 200));
	::GetWindowRect (GetDlgItem (IDC_STATIC_DST_VIEW)->m_hWnd, rect);
	ScreenToClient (rect);
	dc->FillRect (CRect (0, 0, rect.Width (), rect.Height ()), &brush);


	Mat matResize;
	Mat dstColor;
	if (m_matDst.channels () == 1)
		cvtColor (m_matDst, dstColor, COLOR_GRAY2BGR);
	else if (m_matDst.channels () == 4)
		cvtColor (m_matDst, dstColor, COLOR_BGRA2BGR);
	else
		dstColor = m_matDst;
	// 极端长宽比时某一维可能被取整成 0，resize 会失败，这里保底 1 像素
	Size size (std::max (1, (int)(m_dDstScale * m_matDst.cols)),
		std::max (1, (int)(m_dDstScale * m_matDst.rows)));
	resize (dstColor, matResize, size);

	// mask 覆盖：被排除的区域染红，便于涂刷时观察。
	if (!m_matMask.empty () && m_matMask.size () == m_matDst.size ())
	{
		Mat maskResize;
		resize (m_matMask, maskResize, matResize.size (), 0, 0, INTER_NEAREST);
		Mat red = matResize.clone ();
		red.setTo (Scalar (0, 0, 255), maskResize == 0);
		addWeighted (matResize, 0.55, red, 0.45, 0, matResize);
	}
	// 建模后叠加特征点（只画在显示用的副本上，不改 m_matDst 本身）
	DrawTemplateFeaturePoints (matResize, m_dDstScale);

	// 滚轮放大后模板图比视图大：只显示以 m_ptDstOrigin 为左上角的可见区域。
	// 原先靠子窗口被 static 裁切，放大后看不到平移效果，这里主动裁剪。
	ClampDstOrigin ();
	CRect rcView;
	GetDlgItem (IDC_STATIC_DST_VIEW)->GetClientRect (&rcView);
	const int iViewW = std::max (1, rcView.Width ());
	const int iViewH = std::max (1, rcView.Height ());
	int iOffX = (int)std::lround (m_ptDstOrigin.x * m_dDstScale);
	int iOffY = (int)std::lround (m_ptDstOrigin.y * m_dDstScale);
	iOffX = std::min (iOffX, size.width - 1);
	iOffY = std::min (iOffY, size.height - 1);
	const Rect rcShow (iOffX, iOffY,
		std::min (iViewW, size.width - iOffX),
		std::min (iViewH, size.height - iOffY));
	Mat matShow = matResize (rcShow).clone ();
	imshow ("DstView", matShow);
	resizeWindow ("DstView", rcShow.width, rcShow.height);

	::ShowWindow (hWnd, SW_SHOW);
	if (bLearn)
		LearnPattern ();
	pWnd->ReleaseDC (dc);
}

// 模板视图滚轮缩放：以鼠标位置为锚点，下限是"完整显示模板"，上限 8 倍。
// 放大后可在模板图上左键拖动平移（见 OnDstViewMouse）。
void CMatchToolDlg::ZoomDstView (CPoint ptScreen, int zDelta)
{
	if (m_matDst.empty () || zDelta == 0 || m_dDstScale <= 0.0)
		return;

	CRect rcView;
	GetDlgItem (IDC_STATIC_DST_VIEW)->GetWindowRect (&rcView);
	const int mx = ptScreen.x - rcView.left;
	const int my = ptScreen.y - rcView.top;

	const double dOld = m_dDstScale;
	const double dMin = std::max (1e-6, m_dDstFitScale);
	const double dMax = dMin * 8.0;   // 再放大窗口尺寸/内存都不划算
	double dNew = dOld * pow (SCALE_RATIO, zDelta > 0 ? 1 : -1);
	dNew = std::max (dMin, std::min (dMax, dNew));
	if (std::fabs (dNew - dOld) < 1e-9)
		return;

	// 让鼠标下的图像点在缩放前后保持在同一屏幕位置
	const double dImgX = m_ptDstOrigin.x + mx / dOld;
	const double dImgY = m_ptDstOrigin.y + my / dOld;
	m_dDstScale = dNew;
	m_ptDstOrigin.x = dImgX - mx / dNew;
	m_ptDstOrigin.y = dImgY - my / dNew;
	ClampDstOrigin ();
	RefreshDstView (false);
}

// 把平移量限制在模板图范围内（模板完整可见时只能是 0,0）
void CMatchToolDlg::ClampDstOrigin ()
{
	if (m_matDst.empty () || m_dDstScale <= 0.0)
	{
		m_ptDstOrigin = cv::Point2d (0, 0);
		return;
	}
	CRect rcView;
	GetDlgItem (IDC_STATIC_DST_VIEW)->GetClientRect (&rcView);
	const double dMaxX = std::max (0.0, m_matDst.cols - rcView.Width () / m_dDstScale);
	const double dMaxY = std::max (0.0, m_matDst.rows - rcView.Height () / m_dDstScale);
	m_ptDstOrigin.x = std::max (0.0, std::min (m_ptDstOrigin.x, dMaxX));
	m_ptDstOrigin.y = std::max (0.0, std::min (m_ptDstOrigin.y, dMaxY));
}

void CMatchToolDlg::DrawDashLine (Mat& matDraw, Point ptStart, Point ptEnd, Scalar color1, Scalar color2)
{
	LineIterator itLine (matDraw, ptStart, ptEnd, 8, 0);
	int iCount = itLine.count;
	bool bOdd = false;
	for (int i = 0; i < iCount; i+=1, itLine++)
	{
		if (i % 3 == 0)
		{
			//白色BGR
			(*itLine)[0] = (uchar)color2.val[0];
			(*itLine)[1] = (uchar)color2.val[1];
			(*itLine)[2] = (uchar)color2.val[2];
		}
		else
		{
			//紅色BGR
			(*itLine)[0] = (uchar)color1.val[0];
			(*itLine)[1] = (uchar)color1.val[1];
			(*itLine)[2] = (uchar)color1.val[2];
		}

	}
}
void CMatchToolDlg::DrawMarkCross (Mat& matDraw, int iX, int iY, int iLength, Scalar color, int iThickness)
{
	if (matDraw.empty ())
		return;
	Point ptC (iX, iY);
	line (matDraw, ptC - Point (iLength, 0), ptC + Point (iLength, 0), color, iThickness);
	line (matDraw, ptC - Point (0, iLength), ptC + Point (0, iLength), color, iThickness);
}

// 在模板图（Dst 视图的显示副本）上叠出当前模型的全部特征点。
// 坐标系来源：
//   Linemod   GetShapeModelContours(Level=1) 返回相对模板中心的坐标，平移回图像坐标；
//   shapeMatch levels[0].points 相对参考点 (originRow/originCol)，加回去即可；
//   NCC / nccMatch 是灰度模型，没有特征点，这里不画。
void CMatchToolDlg::DrawTemplateFeaturePoints (cv::Mat& matDraw, double dScale)
{
	if (!m_bShowTemplatePoints || matDraw.empty () || m_matDst.empty () || dScale <= 0.0)
		return;

	std::vector<cv::Point2f> vecPts;
	if (m_iAlgo == 1)
	{
		if (m_shapeModel == match::kInvalidModelID)
			return;
		try
		{
			match::GetShapeModelContours (m_shapeModel, 1, &vecPts);
		}
		catch (const std::exception&)
		{
			return;
		}
		const cv::Point2f ptOrigin ((float)(m_matDst.cols / 2.0), (float)(m_matDst.rows / 2.0));
		for (size_t i = 0; i < vecPts.size (); ++i)
			vecPts[i] += ptOrigin;
	}
	else if (m_iAlgo == 2)
	{
		if (m_shapeMatchModel.levels.empty ())
			return;
		const std::vector<match::shapeMatch::ModelPoint>& vecModelPts =
			m_shapeMatchModel.levels[0].points;
		vecPts.reserve (vecModelPts.size ());
		for (size_t i = 0; i < vecModelPts.size (); ++i)
			vecPts.push_back (cv::Point2f (
				(float)(m_shapeMatchModel.originCol + vecModelPts[i].col),
				(float)(m_shapeMatchModel.originRow + vecModelPts[i].row)));
	}
	else
	{
		return;   // NCC 系列没有特征点
	}

	for (size_t i = 0; i < vecPts.size (); ++i)
	{
		const int x = (int)std::lround (vecPts[i].x * dScale);
		const int y = (int)std::lround (vecPts[i].y * dScale);
		if (x < 0 || y < 0 || x >= matDraw.cols || y >= matDraw.rows)
			continue;
		cv::circle (matDraw, cv::Point (x, y), 1, colorGreen, cv::FILLED);
	}

	// 左上角标出点数：调 Contrast / Reduction 时最直观的反馈
	string str = format ("features: %d", (int)vecPts.size ());
	putText (matDraw, str, Point (4, 14), FONT_HERSHEY_PLAIN, 1, colorGreen, 1, LINE_AA);
}
// 形状匹配的结果换算成与 NCC 相同的结构（四角点 + 参考点），供统一显示。
// corners 顺序：左上、右上、右下、左下（与 match::NccMatch 一致）
static match::NccMatch BuildShapeResult (double dRow, double dCol, double dAngleDeg,
	double dScore, int iTemplW, int iTemplH, double dScaleRow = 1.0, double dScaleCol = 1.0)
{
	match::NccMatch res;
	res.row = dRow;
	res.column = dCol;
	res.angle_deg = dAngleDeg;
	res.score = dScore;
	res.scale_row = dScaleRow;
	res.scale_col = dScaleCol;
	const double dRAngle = dAngleDeg * match::ncc::kDeg2Rad;
	res.corners[0] = match::ncc::RowColToReferenceOrigin (dRow, dCol, dAngleDeg,
		iTemplW, iTemplH, cv::Point2d (0, 0));
	res.corners[1] = cv::Point2d (res.corners[0].x + iTemplW * cos (dRAngle),
		res.corners[0].y - iTemplW * sin (dRAngle));
	res.corners[2] = cv::Point2d (res.corners[1].x + iTemplH * sin (dRAngle),
		res.corners[1].y + iTemplH * cos (dRAngle));
	res.corners[3] = cv::Point2d (res.corners[0].x + iTemplH * sin (dRAngle),
		res.corners[0].y + iTemplH * cos (dRAngle));
	return res;
}

// 合并连续/重叠的角度区间。界面的双区间默认是 [-180,0] + [0,180]，
// 合起来就是整圈；如果直接分两次调用，每段都会重建一次灰度/金字塔/梯度，
// 速度几乎翻倍（实测 Dst10 200 matches：单次 360° ~72ms，两次 180° ~150ms）。
// 这里先把能拼成一个连续区间的段拼起来，避免重复预处理。
// 输入/输出都是 (start, extent)，弧度；extent 可为负。
static std::vector<std::pair<double, double> > MergeAngleRanges (
	std::vector<std::pair<double, double> > ranges)
{
	const double kTwoPi = 2.0 * match::ncc::kPi;
	std::vector<std::pair<double, double> > norm;
	norm.reserve (ranges.size ());
	for (size_t i = 0; i < ranges.size (); ++i)
	{
		double start = ranges[i].first;
		double extent = ranges[i].second;
		if (extent < 0)
		{
			start += extent;
			extent = -extent;
		}
		if (extent > kTwoPi)
			extent = kTwoPi;
		norm.push_back (std::make_pair (start, start + extent));
	}
	std::sort (norm.begin (), norm.end (),
		[] (const std::pair<double, double>& a, const std::pair<double, double>& b) {
			return a.first < b.first;
		});

	std::vector<std::pair<double, double> > merged;
	for (size_t i = 0; i < norm.size (); ++i)
	{
		if (merged.empty () || norm[i].first > merged.back ().second + 1e-9)
		{
			merged.push_back (norm[i]);
		}
		else if (norm[i].second > merged.back ().second)
		{
			merged.back ().second = norm[i].second;
		}
	}

	std::vector<std::pair<double, double> > out;
	out.reserve (merged.size ());
	for (size_t i = 0; i < merged.size (); ++i)
	{
		double start = merged[i].first;
		double extent = merged[i].second - merged[i].first;
		if (extent >= kTwoPi - 1e-9)
		{
			extent = kTwoPi;                 // 整圈：避免 359.999... 被当成窄区间
			start = -match::ncc::kPi;        // 与建模范围对齐，便于角度网格复用
		}
		out.push_back (std::make_pair (start, extent));
	}
	return out;
}

// 跨角度区间合并后的重叠抑制。
// 单次 FindShapeModel / FindShapeModels 内部已经按 MaxOverlap 抑制过重叠，
// 但界面在双区间模式下会查两次再拼在一起 —— 同一个目标在两段角度里都命中
// 时（旋转对称件尤其常见）就会报两条。这里按"旋转矩形交集 / 较小面积 >
// MaxOverlap"只留分数高的那条。先用外接圆快速排除，再做凸多边形求交。
static void SuppressOverlap (std::vector<match::NccMatch>& vec, double dMaxOverlap)
{
	if ((int)vec.size () < 2 || dMaxOverlap >= 1.0)
		return;

	struct Item
	{
		cv::Point2f center;
		double radius = 0;
		double area = 0;
		std::vector<cv::Point2f> poly;
	};
	std::vector<Item> vecItem (vec.size ());
	for (size_t i = 0; i < vec.size (); ++i)
	{
		Item& it = vecItem[i];
		it.poly.resize (4);
		for (int k = 0; k < 4; ++k)
			it.poly[k] = cv::Point2f ((float)vec[i].corners[k].x, (float)vec[i].corners[k].y);
		it.center = cv::Point2f ((it.poly[0].x + it.poly[1].x + it.poly[2].x + it.poly[3].x) * 0.25f,
			(it.poly[0].y + it.poly[1].y + it.poly[2].y + it.poly[3].y) * 0.25f);
		it.radius = cv::norm (it.poly[0] - it.center);
		it.area = std::max (1e-9, (double)cv::contourArea (it.poly));
	}

	std::vector<size_t> vecKeep;
	std::vector<cv::Point2f> vecInter;
	for (size_t i = 0; i < vec.size (); ++i)
	{
		bool bSkip = false;
		for (size_t j : vecKeep)
		{
			if (cv::norm (vecItem[i].center - vecItem[j].center) >
				vecItem[i].radius + vecItem[j].radius)
				continue;
			const double dInter =
				cv::intersectConvexConvex (vecItem[i].poly, vecItem[j].poly, vecInter, true);
			const double dMinArea = std::min (vecItem[i].area, vecItem[j].area);
			if (dInter > dMaxOverlap * dMinArea)
			{
				bSkip = true;
				break;
			}
		}
		if (!bSkip)
			vecKeep.push_back (i);
	}

	std::vector<match::NccMatch> vecOut;
	vecOut.reserve (vecKeep.size ());
	for (size_t i : vecKeep)
		vecOut.push_back (vec[i]);
	vec.swap (vecOut);
}

CString CMatchToolDlg::AlgoName () const
{
	if (m_iAlgo == 1)
		return L"Shape (Linemod)";
	if (m_iAlgo == 2)
		return L"shapeMatch";
	if (m_iAlgo == 3)
		return L"nccMatch (HALCON)";
	return L"NCC (open source core)";
}

// ================= Shape 建模参数控件 =================

void CMatchToolDlg::InitShapeParamControls ()
{
	// 右側新增的一列：.rc 裡的對話框已從 687x360 加寬到 760x360。
	//
	// 為什麼只加寬到 760：這個對話框在 125% 縮放的 1920x1080 螢幕上，
	// 1 對話框單位 = 2.5 個螢幕像素，能放下的最大寬度就是 1920/2.5 = 768 單位。
	// 超過的話 Windows 會把視窗裁到螢幕寬度（實測填 852 時客戶區只有 769 單位寬，
	// 右邊的控件直接跑到視窗外）。760 留了一點餘量。
	//
	// 控件一律用**成員變數**建立（CButton/CStatic/CEdit/CComboBox 的 Create），
	// 座標一律用對話框單位寫死、再用 MapDialogRect 換算成畫素。
	// 這兩條都是踩過坑才定下來的：
	//   - 用「局部 CWnd + Create + Detach」建出來的控件整組不顯示，
	//     畫面上只剩用成員變數建的 ComboBox（見 build/shot.png 那份截圖）；
	//   - ::MapDialogRect 那個全域版本在這裡也不對，要用 CDialog 的成員版本。
	CRect rc;

	rc.SetRect (672, 0, 672 + 86, 100);
	MapDialogRect (&rc);
	VERIFY (m_grpShape.Create (L"Shape Model",
		BS_GROUPBOX | WS_CHILD | WS_VISIBLE, rc, this, IDC_GROUP_SHAPE));

	// 這一列只有 76 單位（190px）可用，是量著分佈的：面板字型是 11.5pt
	// Times New Roman，比 9pt 寬不少（"Pyramid Level:" 這種 14 字元的
	// 就要 90px 上下）。
	//   - 標籤 46 單位（115px）：角度那行原來寫 "Angle Step (deg):"，
	//     約 110px 頂到邊，會被裁成 "Angle Step:"，縮成 "Angle(deg):" 才安全；
	//   - 輸入框 26 單位（65px）：下拉框的箭頭按鈕就吃掉 17px，
	//     24 單位時 "auto" 會被截成 "aut"。
	struct { UINT nID; LPCWSTR lpszText; int x, y, w; } aLabels[] = {
		{ IDC_STATIC_SHAPE_LEVELS,      L"Pyramid Level:",    676, 15, 46 },
		{ IDC_STATIC_SHAPE_STEP,        L"Angle(deg):",       676, 29, 46 },
		{ IDC_STATIC_SHAPE_CONTRAST,    L"Contrast:",         676, 43, 46 },
		{ IDC_STATIC_SHAPE_MINCONTRAST, L"Min Contrast:",     676, 57, 46 },
		{ IDC_STATIC_SHAPE_REDUCTION,   L"Reduction:",        676, 71, 46 },
		{ IDC_STATIC_SHAPE_SEARCHLEVEL, L"Search Level:",     676, 85, 46 },
	};
	for (int i = 0; i < _countof (aLabels); ++i)
	{
		rc.SetRect (aLabels[i].x, aLabels[i].y, aLabels[i].x + aLabels[i].w, aLabels[i].y + 8);
		MapDialogRect (&rc);
		VERIFY (m_aShapeLabel[i].Create (aLabels[i].lpszText,
			SS_LEFT | WS_CHILD | WS_VISIBLE, rc, this, aLabels[i].nID));
	}

	// 編輯框統一右對齊到 752（分組框右邊 758 再內縮 6）
	struct { UINT nID; int y; } aEdits[] = {
		{ IDC_EDIT_SHAPE_LEVELS,      12 },
		{ IDC_EDIT_SHAPE_STEP,        26 },
		{ IDC_EDIT_SHAPE_CONTRAST,    40 },
		{ IDC_EDIT_SHAPE_MINCONTRAST, 54 },
		{ IDC_EDIT_SHAPE_SEARCHLEVEL, 82 },
	};
	for (int i = 0; i < _countof (aEdits); ++i)
	{
		rc.SetRect (726, aEdits[i].y, 726 + 26, aEdits[i].y + 12);
		MapDialogRect (&rc);
		VERIFY (m_aShapeEdit[i].Create (
			ES_AUTOHSCROLL | WS_BORDER | WS_TABSTOP | WS_CHILD | WS_VISIBLE,
			rc, this, aEdits[i].nID));
	}

	// Reduction 下拉框：用短名，對應 match 的 Optimization 檔位
	rc.SetRect (726, 68, 726 + 26, 138);   // 高度含展開的列表
	MapDialogRect (&rc);
	VERIFY (m_cbShapeReduction.Create (
		CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP | WS_CHILD | WS_VISIBLE, rc, this,
		IDC_COMBO_SHAPE_REDUCTION));
	m_cbShapeReduction.AddString (L"auto");
	m_cbShapeReduction.AddString (L"none");
	m_cbShapeReduction.AddString (L"low");
	m_cbShapeReduction.AddString (L"medium");
	m_cbShapeReduction.AddString (L"high");
	m_cbShapeReduction.SetCurSel (0);

	// 成員變數的初值填進控件（下標順序和上面的 aEdits 對應）
	CString str;
	str.Format (L"%d", m_iShapeLevels);
	m_aShapeEdit[0].SetWindowText (str);
	str.Format (L"%g", m_dShapeStepDeg);
	m_aShapeEdit[1].SetWindowText (str);
	str.Format (L"%g", m_dShapeContrast);
	m_aShapeEdit[2].SetWindowText (str);
	str.Format (L"%g", m_dShapeMinContrast);
	m_aShapeEdit[3].SetWindowText (str);
	str.Format (L"%d", m_iShapeSearchLevels);
	m_aShapeEdit[4].SetWindowText (str);

	// 這一列不進 m_listRect，享受不到 OnInitDialog 裡那個"給所有子控件設字型"的
	// 迴圈，所以自己設一遍
	m_grpShape.SetFont (&m_font);
	for (int i = 0; i < _countof (m_aShapeLabel); ++i)
		m_aShapeLabel[i].SetFont (&m_font);
	for (int i = 0; i < _countof (m_aShapeEdit); ++i)
		m_aShapeEdit[i].SetFont (&m_font);
	m_cbShapeReduction.SetFont (&m_font);

	// Search 组：SubPixel / Metric。放在 Shape Model 组下方，属于 Shape 页。
	rc.SetRect (672, 102, 758, 154);
	MapDialogRect (&rc);
	VERIFY (m_grpSearch.Create (L"Search",
		BS_GROUPBOX | WS_CHILD | WS_VISIBLE, rc, this, IDC_GROUP_SEARCH));

	rc.SetRect (676, 114, 704, 122);
	MapDialogRect (&rc);
	VERIFY (m_stSubPixel.Create (L"SubPixel:", SS_LEFT | WS_CHILD | WS_VISIBLE,
		rc, this, IDC_STATIC_SUBPIXEL));
	rc.SetRect (704, 112, 754, 150);
	MapDialogRect (&rc);
	VERIFY (m_cbSubPixel.Create (
		CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP | WS_CHILD | WS_VISIBLE,
		rc, this, IDC_COMBO_SUBPIXEL));
	// 控件窄，显示短名；完整字符串由 SubPixelMode() 映射。
	m_cbSubPixel.AddString (L"none");
	m_cbSubPixel.AddString (L"interp");
	m_cbSubPixel.AddString (L"LSQ");
	m_cbSubPixel.AddString (L"LSQ hi");
	m_cbSubPixel.AddString (L"LSQ vhi");
	m_cbSubPixel.SetCurSel (2);
	m_cbSubPixel.SendMessage (CB_SETDROPPEDWIDTH, 150, 0);

	rc.SetRect (676, 130, 704, 138);
	MapDialogRect (&rc);
	VERIFY (m_stMetric.Create (L"Metric:", SS_LEFT | WS_CHILD | WS_VISIBLE,
		rc, this, IDC_STATIC_METRIC));
	rc.SetRect (704, 128, 754, 166);
	MapDialogRect (&rc);
	VERIFY (m_cbMetric.Create (
		CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP | WS_CHILD | WS_VISIBLE,
		rc, this, IDC_COMBO_METRIC));
	m_cbMetric.AddString (L"use");
	m_cbMetric.AddString (L"global");
	m_cbMetric.AddString (L"local");
	m_cbMetric.SetCurSel (0);
	m_cbMetric.SendMessage (CB_SETDROPPEDWIDTH, 190, 0);

	m_grpSearch.SetFont (&m_font);
	m_stSubPixel.SetFont (&m_font);
	m_stMetric.SetFont (&m_font);
	// 下拉框用 8.5pt：11.5pt Times 下 "least_squares" 会被箭头裁掉。
	m_fontCombo.CreatePointFont (85, L"Times New Roman", NULL);
	m_cbSubPixel.SetFont (&m_fontCombo);
	m_cbMetric.SetFont (&m_fontCombo);
}

CString CMatchToolDlg::SubPixelMode () const
{
	static const wchar_t* aModes[] = {
		L"none", L"interpolation", L"least_squares",
		L"least_squares_high", L"least_squares_very_high"
	};
	int i = m_cbSubPixel.GetCurSel ();
	if (i < 0 || i >= _countof (aModes))
		i = 2;
	return CString (aModes[i]);
}

CString CMatchToolDlg::MetricMode () const
{
	static const wchar_t* aModes[] = {
		L"use_polarity", L"ignore_global_polarity", L"ignore_local_polarity"
	};
	int i = m_cbMetric.GetCurSel ();
	if (i < 0 || i >= _countof (aModes))
		i = 0;
	return CString (aModes[i]);
}

void CMatchToolDlg::OnCbnSelchangeComboMetric ()
{
	// nccMatch 的模型会缓存；metric 烘进模型，切换后必须重建。
	m_nccMatchModel = match::nccMatch::NccModel ();
	m_iNccMatchLevelsUsed = 0;
}

// ================= Scale 搜索参数控件 =================
// 放在 Shape Model 分组框正下方（x 仍为 672..758）。这些控件同样用成员变量
// 动态建立、不进 m_listRect，因此不会参与 OnSize 的整体缩放。
void CMatchToolDlg::InitScaleParamControls ()
{
	CRect rc;
	rc.SetRect (672, 104, 672 + 86, 104 + 180);
	MapDialogRect (&rc);
	VERIFY (m_grpScale.Create (L"Scale Search",
		BS_GROUPBOX | WS_CHILD | WS_VISIBLE, rc, this, IDC_GROUP_SCALE));

	// 模式下拉框
	CRect rcModeLabel (676, 118, 704, 126);
	MapDialogRect (&rcModeLabel);
	m_aScaleLabel[0].Create (L"Scale:", SS_LEFT | WS_CHILD | WS_VISIBLE, rcModeLabel, this,
		IDC_STATIC_SCALE_MODE);
	CRect rcMode (706, 116, 706 + 46, 116 + 100);
	MapDialogRect (&rcMode);
	VERIFY (m_cbScaleMode.Create (
		CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP | WS_CHILD | WS_VISIBLE, rcMode, this,
		IDC_COMBO_SCALE_MODE));
	m_cbScaleMode.AddString (L"None");
	m_cbScaleMode.AddString (L"Scaled");
	m_cbScaleMode.AddString (L"Aniso");
	m_cbScaleMode.SetCurSel (m_iScaleMode);

	// S/R/C 各三行：min / max / step。下标顺序与 m_aScaleEdit 一致：
	//   0..2 = S(uniform), 3..5 = R(aniso row), 6..8 = C(aniso col)
	struct
	{
		UINT nLabelID, nEditID;
		LPCWSTR lpszText;
	} aRows[] = {
		{ IDC_STATIC_SCALE_SMIN,  IDC_EDIT_SCALE_SMIN,  L"S min:" },
		{ IDC_STATIC_SCALE_SMAX,  IDC_EDIT_SCALE_SMAX,  L"S max:" },
		{ IDC_STATIC_SCALE_SSTEP, IDC_EDIT_SCALE_SSTEP, L"S step:" },
		{ IDC_STATIC_SCALE_RMIN,  IDC_EDIT_SCALE_RMIN,  L"R min:" },
		{ IDC_STATIC_SCALE_RMAX,  IDC_EDIT_SCALE_RMAX,  L"R max:" },
		{ IDC_STATIC_SCALE_RSTEP, IDC_EDIT_SCALE_RSTEP, L"R step:" },
		{ IDC_STATIC_SCALE_CMIN,  IDC_EDIT_SCALE_CMIN,  L"C min:" },
		{ IDC_STATIC_SCALE_CMAX,  IDC_EDIT_SCALE_CMAX,  L"C max:" },
		{ IDC_STATIC_SCALE_CSTEP, IDC_EDIT_SCALE_CSTEP, L"C step:" },
	};
	for (int i = 0; i < _countof (aRows); ++i)
	{
		const int y = 136 + i * 16;
		CRect rcLabel (676, y + 2, 676 + 44, y + 10);
		MapDialogRect (&rcLabel);
		VERIFY (m_aScaleLabel[i + 1].Create (aRows[i].lpszText,
			SS_LEFT | WS_CHILD | WS_VISIBLE, rcLabel, this, aRows[i].nLabelID));

		CRect rcEdit (724, y, 724 + 28, y + 12);
		MapDialogRect (&rcEdit);
		VERIFY (m_aScaleEdit[i].Create (
			ES_AUTOHSCROLL | WS_BORDER | WS_TABSTOP | WS_CHILD | WS_VISIBLE, rcEdit, this,
			aRows[i].nEditID));
	}

	const double aDefaults[] = {
		m_dScaleMin, m_dScaleMax, m_dScaleStep,
		m_dScaleRowMin, m_dScaleRowMax, m_dScaleRowStep,
		m_dScaleColMin, m_dScaleColMax, m_dScaleColStep,
	};
	for (int i = 0; i < _countof (m_aScaleEdit); ++i)
	{
		CString str;
		str.Format (L"%g", aDefaults[i]);
		m_aScaleEdit[i].SetWindowText (str);
	}

	m_grpScale.SetFont (&m_font);
	m_cbScaleMode.SetFont (&m_font);
	for (int i = 0; i < _countof (m_aScaleLabel); ++i)
		m_aScaleLabel[i].SetFont (&m_font);
	for (int i = 0; i < _countof (m_aScaleEdit); ++i)
		m_aScaleEdit[i].SetFont (&m_font);
}

void CMatchToolDlg::InitParamTabs ()
{
	// 右侧参数区改成四页 Tab：Basic / Shape / Scale / Mask。
	// Basic：Language / Algorithm + Parameter Setting + Debug/SIMD/SubPixel；
	// Shape / Scale / Mask：原来的三组参数。
	// 所有控件仍是对话框的子窗口，Tab 只负责切换显示；这样不必改 .rc/语言资源。
	m_pageBasic.clear ();
	m_pageShape.clear ();
	m_pageScale.clear ();
	m_pageMask.clear ();

	CRect rcTab (555, 0, 690, 195);
	MapDialogRect (&rcTab);
	VERIFY (m_tabParam.Create (
		WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | WS_TABSTOP | TCS_HOTTRACK,
		rcTab, this, IDC_TAB_PARAM));
	m_tabParam.SetFont (&m_font);
	m_tabParam.InsertItem (0, L"Basic");
	m_tabParam.InsertItem (1, L"Shape");
	m_tabParam.InsertItem (2, L"Scale");
	m_tabParam.InsertItem (3, L"Mask");
	m_tabParam.SetCurSel (0);
	// 已有控件是 Tab 的兄弟窗口，把 Tab 放到底层，控件才能显示在页面之上。
	m_tabParam.SetWindowPos (&CWnd::wndBottom, 0, 0, 0, 0,
		SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE);

	CRect rcPage;
	m_tabParam.GetClientRect (&rcPage);
	m_tabParam.AdjustRect (FALSE, &rcPage);
	m_tabParam.ClientToScreen (&rcPage);
	ScreenToClient (&rcPage);

	const int padX = 6;
	const int padY = 6;
	auto addPage = [](std::vector<HWND>& page, CWnd* p) {
		if (p != nullptr && p->GetSafeHwnd () != nullptr)
			page.push_back (p->GetSafeHwnd ());
	};

	// ---- Basic 页：Language / Algorithm ----
	int basicY = rcPage.top + 4;
	CWnd* pLanLabel = GetDlgItem (IDC_STATIC_LANGUAGE);
	const int labelW = 78;
	const int comboW = std::max (120, rcPage.Width () - 2 * padX - labelW - 2);
	if (pLanLabel != nullptr)
	{
		pLanLabel->MoveWindow (rcPage.left + padX, basicY + 3, labelW, 16);
		addPage (m_pageBasic, pLanLabel);
	}
	m_cbLanSelect.MoveWindow (rcPage.left + padX + labelW + 2, basicY, comboW, 22);
	m_cbLanSelect.SendMessage (CB_SETMINVISIBLE, 10, 0);
	addPage (m_pageBasic, &m_cbLanSelect);
	basicY += 28;
	m_stAlgo.MoveWindow (rcPage.left + padX, basicY + 3, labelW, 16);
	addPage (m_pageBasic, &m_stAlgo);
	m_cbAlgo.MoveWindow (rcPage.left + padX + labelW + 2, basicY, comboW, 22);
	m_cbAlgo.SendMessage (CB_SETMINVISIBLE, 10, 0);
	addPage (m_pageBasic, &m_cbAlgo);

	// ---- Basic 页：Parameter Setting 整组平移 ----
	// 原组在 x555..672/y0..124；按原像素布局整体搬到 Language/Algorithm 下方。
	CRect rcParam (555, 0, 672, 124);
	if (CWnd* pParamGroup = GetDlgItem (IDC_GROUP_PARAMS))
	{
		pParamGroup->GetWindowRect (&rcParam);
		ScreenToClient (&rcParam);
	}
	else
		MapDialogRect (&rcParam);
	const int paramDx = rcPage.left + padX - rcParam.left;
	const int paramTop = rcPage.top + 56;
	const double paramF = std::min (1.0,
		(double)(rcPage.Height () - (paramTop - rcPage.top) - 32) /
			std::max (1, rcParam.Height ()));
	auto moveParam = [&](CWnd* p) {
		if (p == nullptr || p->GetSafeHwnd () == nullptr)
			return;
		CRect r;
		p->GetWindowRect (&r);
		ScreenToClient (&r);
		const int newY = paramTop + (int)((r.top - rcParam.top) * paramF + 0.5);
		const int newH = std::max (16, (int)(r.Height () * paramF + 0.5));
		p->MoveWindow (r.left + paramDx, newY, r.Width (), newH);
		addPage (m_pageBasic, p);
	};
	moveParam (GetDlgItem (IDC_GROUP_PARAMS));
	const UINT aParamIds[] = {
		IDC_STATIC_MAX_POS, IDC_STATIC_MAX_OVERLAP, IDC_STATIC_SCORE,
		IDC_STATIC_TOLERANCE_ANGLE, IDC_STATIC_MIN_REDUCE_AREA,
		IDC_EDIT_MAX_POS, IDC_EDIT_MAX_OVERLAP, IDC_EDIT_SCORE,
		IDC_EDIT_TOLERANCE_ANGLE, IDC_EDIT_MIN_REDUCE_AREA,
		IDC_BUTTON_CHANGE_TOLERANCE_MODE,
		IDC_EDIT_TOLERANCE1, IDC_EDIT_TOLERANCE2,
		IDC_EDIT_TOLERANCE3, IDC_EDIT_TOLERANCE4,
	};
	for (UINT id : aParamIds)
		moveParam (GetDlgItem (id));
	// Tolerance 的 "~" 分隔符也是 IDC_STATIC（重号），按文本识别后一起移动。
	for (CWnd* p = GetWindow (GW_CHILD); p != nullptr; p = p->GetNextWindow ())
	{
		wchar_t cls[32] = {0};
		::GetClassNameW (p->GetSafeHwnd (), cls, _countof (cls));
		CString txt;
		p->GetWindowText (txt);
		if (wcscmp (cls, L"Static") == 0 && txt == L"~")
			moveParam (p);
	}

	// ---- Basic 页：Debug / SIMD / SubPixel 放到页底部 ----
	const int dbgY = rcPage.bottom - 28;
	struct { UINT id; int x; int w; } aDbg[] = {
		{ IDC_CHECK_DEBUG,     0,   70 },
		{ IDC_CHECK_SIMD,      80,  60 },
	};
	for (int i = 0; i < _countof (aDbg); ++i)
	{
		if (CWnd* p = GetDlgItem (aDbg[i].id))
		{
			p->MoveWindow (rcPage.left + padX + aDbg[i].x, dbgY, aDbg[i].w, 20);
			addPage (m_pageBasic, p);
		}
	}
	// 旧的 SubPixel 复选框由 Shape 页的 SubPixel 下拉框取代。
	if (CWnd* p = GetDlgItem (IDC_CHECK_SUBPIXEL))
	{
		m_bSubPixel.SetCheck (BST_CHECKED);   // 旧 Shape/NCC 路径仍按 least_squares
		p->ShowWindow (SW_HIDE);
	}

	// ---- Shape 页：整组平移 ----
	CRect rcShape (672, 0, 758, 100);
	m_grpShape.GetWindowRect (&rcShape);
	ScreenToClient (&rcShape);
	const int shapeDx = rcPage.left + padX - rcShape.left;
	const int shapeDy = rcPage.top + padY - rcShape.top;
	auto moveShape = [&](CWnd* p) {
		if (p == nullptr || p->GetSafeHwnd () == nullptr)
			return;
		CRect r;
		p->GetWindowRect (&r);
		ScreenToClient (&r);
		p->MoveWindow (r.left + shapeDx, r.top + shapeDy, r.Width (), r.Height ());
		addPage (m_pageShape, p);
	};
	moveShape (&m_grpShape);
	for (int i = 0; i < _countof (m_aShapeLabel); ++i)
		moveShape (&m_aShapeLabel[i]);
	for (int i = 0; i < _countof (m_aShapeEdit); ++i)
		moveShape (&m_aShapeEdit[i]);
	moveShape (&m_cbShapeReduction);
	moveShape (&m_grpSearch);
	moveShape (&m_stSubPixel);
	moveShape (&m_stMetric);
	moveShape (&m_cbSubPixel);
	moveShape (&m_cbMetric);

	// ---- Scale 页：整组平移；内容高度不够时按比例压缩纵向间距 ----
	CRect rcScale (672, 104, 758, 284);
	m_grpScale.GetWindowRect (&rcScale);
	ScreenToClient (&rcScale);
	const int scaleDx = rcPage.left + padX - rcScale.left;
	const double scaleF = std::min (1.0, (double)(rcPage.Height () - 2 * padY) /
		std::max (1, rcScale.Height ()));
	auto moveScale = [&](CWnd* p) {
		if (p == nullptr || p->GetSafeHwnd () == nullptr)
			return;
		CRect r;
		p->GetWindowRect (&r);
		ScreenToClient (&r);
		const int newY = rcPage.top + padY +
			(int)((r.top - rcScale.top) * scaleF + 0.5);
		const int newH = std::max (16, (int)(r.Height () * scaleF + 0.5));
		p->MoveWindow (r.left + scaleDx, newY, r.Width (), newH);
		addPage (m_pageScale, p);
	};
	moveScale (&m_grpScale);
	for (int i = 0; i < _countof (m_aScaleLabel); ++i)
		moveScale (&m_aScaleLabel[i]);
	for (int i = 0; i < _countof (m_aScaleEdit); ++i)
		moveScale (&m_aScaleEdit[i]);
	moveScale (&m_cbScaleMode);

	// ---- Mask 页：三行 ----
	const int mx = rcPage.left + padX;
	const int my0 = rcPage.top + padY;
	const int mw = rcPage.Width () - 2 * padX;
	const int mh = rcPage.Height () - 2 * padY;
	const int rowH = std::max (24, std::min (40, mh / 3));
	const int btnH = std::max (16, std::min (28, rowH - 4));
	const int halfW = (mw - 4) / 2;
	int my = my0;
	m_btnDrawRoi.Create (L"Draw ROI", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
		CRect (mx, my, mx + halfW, my + btnH), this, IDC_BTN_DRAW_ROI);
	m_btnMaskBrush.Create (L"Brush", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
		CRect (mx + halfW + 4, my, mx + mw, my + btnH), this, IDC_BTN_MASK_BRUSH);
	my += rowH;
	m_btnMaskApply.Create (L"Apply Mask", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
		CRect (mx, my, mx + halfW, my + btnH), this, IDC_BTN_MASK_APPLY);
	m_btnMaskClear.Create (L"Clear", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
		CRect (mx + halfW + 4, my, mx + mw, my + btnH), this, IDC_BTN_MASK_CLEAR);
	my += rowH;
	const int eraseW = 66;
	const int editW = 44;
	m_ckMaskErase.Create (L"Erase", WS_CHILD | WS_VISIBLE | BS_AUTOCHECKBOX,
		CRect (mx, my + 2, mx + eraseW, my + 18), this, IDC_CHECK_MASK_ERASE);
	m_ckMaskErase.SetCheck (BST_CHECKED);
	m_editBrushSize.Create (WS_CHILD | WS_VISIBLE | WS_BORDER | ES_NUMBER | ES_AUTOHSCROLL,
		CRect (mx + eraseW + 4, my, mx + eraseW + 4 + editW, my + btnH),
		this, IDC_EDIT_BRUSH_SIZE);
	m_editBrushSize.SetWindowText (L"8");
	m_stBrush.Create (L"px", WS_CHILD | WS_VISIBLE | SS_LEFT,
		CRect (mx + eraseW + 4 + editW + 2, my + 2,
			mx + eraseW + 4 + editW + 26, my + 18), this, IDC_STATIC_BRUSH);

	CWnd* maskCtrls[] = { &m_btnDrawRoi, &m_btnMaskBrush, &m_btnMaskApply, &m_btnMaskClear,
		&m_ckMaskErase, &m_stBrush, &m_editBrushSize };
	for (CWnd* p : maskCtrls)
	{
		p->SetFont (&m_font);
		addPage (m_pageMask, p);
	}

	ShowParamPage (0);
}

void CMatchToolDlg::ShowParamPage (int page)
{
	if (!m_tabParam.GetSafeHwnd ())
		return;
	if (page < 0 || page > 3)
		page = 0;
	std::vector<HWND>* pages[4] = { &m_pageBasic, &m_pageShape, &m_pageScale, &m_pageMask };
	for (int i = 0; i < 4; ++i)
		for (HWND h : *pages[i])
			if (h != nullptr && ::IsWindow (h))
				::ShowWindow (h, (i == page) ? SW_SHOW : SW_HIDE);
	m_tabParam.SetCurSel (page);
	UpdateMaskControls ();
}

void CMatchToolDlg::OnTcnSelchangeTabParam (NMHDR* pNMHDR, LRESULT* pResult)
{
	if (m_tabParam.GetSafeHwnd ())
		ShowParamPage (m_tabParam.GetCurSel ());
	if (pResult != nullptr)
		*pResult = 0;
	(void)pNMHDR;
}

void CMatchToolDlg::UpdateMaskControls ()
{
	if (!m_btnDrawRoi.GetSafeHwnd ())
		return;
	const BOOL bMaskAlgo = (m_iAlgo == 2 || m_iAlgo == 3);
	m_btnMaskBrush.EnableWindow (bMaskAlgo);
	m_btnMaskApply.EnableWindow (bMaskAlgo);
	m_btnMaskClear.EnableWindow (bMaskAlgo);
	m_ckMaskErase.EnableWindow (bMaskAlgo);
	m_editBrushSize.EnableWindow (bMaskAlgo);
	if (!bMaskAlgo)
	{
		m_bBrushMode = false;
		m_bRoiMode = false;
	}
}

void CMatchToolDlg::ResetMaskFull ()
{
	++m_nMaskVersion;        // mask 变了，shapeMatch / nccMatch 的模型签名随之失效
	if (m_matDst.empty ())
	{
		m_matMask = cv::Mat ();
		return;
	}
	m_matMask = cv::Mat (m_matDst.size (), CV_8U, cv::Scalar (255));
}

int CMatchToolDlg::BrushRadius ()
{
	CWnd* pEdit = GetDlgItem (IDC_EDIT_BRUSH_SIZE);
	if (!pEdit)
		return 4;
	CString str;
	pEdit->GetWindowText (str);
	int v = _wtoi (str);
	v = std::max (1, std::min (100, v));
	return std::max (1, v / 2);
}

void CMatchToolDlg::OnBnClickedDrawRoi ()
{
	if (m_matSrc.empty ())
	{
		AfxMessageBox (L"请先载入源图（Source）");
		return;
	}
	UpdateRoiRubber (nullptr);
	m_bRoiMode = true;
	m_bBrushMode = false;
	m_strAlgoHint = L"ROI: drag a rectangle on the Source image";
	m_statusBar.SetPaneText (0, m_strAlgoHint);
}

void CMatchToolDlg::OnBnClickedMaskBrush ()
{
	if (m_matDst.empty ())
	{
		AfxMessageBox (L"请先创建/载入模板（Dst）");
		return;
	}
	m_bBrushMode = !m_bBrushMode;
	m_bRoiMode = false;
	m_btnMaskBrush.SetWindowText (m_bBrushMode ? L"Brush ON" : L"Brush");
	m_strAlgoHint = m_bBrushMode
		? L"Brush: drag on the template (Erase checked = remove, right-drag = restore)"
		: L"Brush off";
	m_statusBar.SetPaneText (0, m_strAlgoHint);
}

void CMatchToolDlg::OnBnClickedMaskApply ()
{
	if (m_matDst.empty ())
		return;
	if (m_matMask.empty () || m_matMask.size () != m_matDst.size ())
		ResetMaskFull ();
	// mask 版本号已经变了，模型签名随之失效；这里立即重建当前算法的模型。
	m_nccMatchModel = match::nccMatch::NccModel ();
	m_iNccMatchLevelsUsed = 0;
	m_dNccMatchLearnMs = -1.0;
	LearnPattern ();
	if (m_bShowTemplatePoints)
		RefreshDstView (false);   // 按新模型重画特征点
}

void CMatchToolDlg::OnBnClickedMaskClear ()
{
	ResetMaskFull ();
	if (!m_matDst.empty ())
	{
		m_nccMatchModel = match::nccMatch::NccModel ();
		m_iNccMatchLevelsUsed = 0;
		m_dNccMatchLearnMs = -1.0;
		LearnPattern ();
		RefreshDstView (false);   // 放在建模之后：特征点按新模型重画
	}
}

void CMatchToolDlg::CropTemplateFromRoi (const cv::Rect& rectIn)
{
	if (m_matSrc.empty ())
		return;
	cv::Rect rect = rectIn & cv::Rect (0, 0, m_matSrc.cols, m_matSrc.rows);
	if (rect.width < 8 || rect.height < 8)
	{
		AfxMessageBox (L"ROI 太小（至少 8x8）");
		return;
	}
	m_matDst = m_matSrc (rect).clone ();
	ResetMaskFull ();
	LoadDst ();                  // 清模型 + RefreshDstView(false?) -> LearnPattern
	m_bBrushMode = true;
	m_bRoiMode = false;
	m_btnMaskBrush.SetWindowText (L"Brush ON");
	UpdateMaskControls ();
}

void CMatchToolDlg::UpdateRoiRubber (const CRect* rc)
{
	HWND hWnd = (HWND)cvGetWindowHandle ("SrcView");
	if (!hWnd)
		return;
	CWnd* pWnd = CWnd::FromHandle (hWnd);
	CDC* pDC = pWnd ? pWnd->GetDC () : nullptr;
	if (!pDC)
		return;
	// DrawFocusRect 是 XOR：同一个矩形画两次就恢复原像素。
	// 先擦掉上一帧，再画当前帧，避免鼠标移动时叠出很多个框。
	if (m_bRoiRubber)
		pDC->DrawFocusRect (&m_rcRoiRubber);
	if (rc != nullptr)
	{
		pDC->DrawFocusRect (rc);
		m_rcRoiRubber = *rc;
		m_bRoiRubber = true;
	}
	else
	{
		m_bRoiRubber = false;
	}
	pWnd->ReleaseDC (pDC);
}

void CMatchToolDlg::OnSrcViewMouse (int event, int x, int y)
{
	if (!m_bRoiMode)
		return;
	if (event == cv::EVENT_MOUSEMOVE && m_bPainting &&
		(::GetKeyState (VK_LBUTTON) & 0x8000) == 0)
	{
		// 在窗口外松开左键时收不到 LBUTTONUP，这里兜底擦掉橡皮筋。
		UpdateRoiRubber (nullptr);
		m_bPainting = false;
		return;
	}
	if (event == cv::EVENT_LBUTTONDOWN)
	{
		// 开始新的一笔之前先擦掉可能残留的旧框。
		UpdateRoiRubber (nullptr);
		m_ptRoiStart = CPoint (x, y);
		m_ptRoiEnd = m_ptRoiStart;
		m_bPainting = true;
	}
	else if (event == cv::EVENT_MOUSEMOVE && m_bPainting)
	{
		m_ptRoiEnd = CPoint (x, y);
		// OpenCV 没有“按窗口名画矩形”的重载，直接在同窗的 GDI DC 上画橡皮筋。
		CRect rc (std::min (m_ptRoiStart.x, m_ptRoiEnd.x),
			std::min (m_ptRoiStart.y, m_ptRoiEnd.y),
			std::max (m_ptRoiStart.x, m_ptRoiEnd.x),
			std::max (m_ptRoiStart.y, m_ptRoiEnd.y));
		if (!m_bRoiRubber || rc != m_rcRoiRubber)
			UpdateRoiRubber (&rc);
	}
	else if (event == cv::EVENT_LBUTTONUP && m_bPainting)
	{
		m_ptRoiEnd = CPoint (x, y);
		m_bPainting = false;
		UpdateRoiRubber (nullptr);      // 抬起后擦掉橡皮筋，再刷新图像
		const int x0 = std::min (m_ptRoiStart.x, m_ptRoiEnd.x);
		const int y0 = std::min (m_ptRoiStart.y, m_ptRoiEnd.y);
		const int x1 = std::max (m_ptRoiStart.x, m_ptRoiEnd.x);
		const int y1 = std::max (m_ptRoiStart.y, m_ptRoiEnd.y);
		const double scale = std::max (1e-9, m_dNewScale);
		const int scrollX = m_hScrollBar.GetScrollPos ();
		const int scrollY = m_vScrollBar.GetScrollPos ();
		cv::Rect rect ((int)std::lround ((x0 + scrollX) / scale),
			(int)std::lround ((y0 + scrollY) / scale),
			std::max (1, (int)std::lround ((x1 - x0) / scale)),
			std::max (1, (int)std::lround ((y1 - y0) / scale)));
		m_bRoiMode = false;
		CropTemplateFromRoi (rect);
		RefreshSrcView ();
	}
}

void CMatchToolDlg::OnDstViewMouse (int event, int x, int y)
{
	if (m_matDst.empty ())
		return;

	// 未进入涂刷模式时：左键拖动 = 平移放大后的模板视图（模板完整可见时不动）。
	if (!m_bBrushMode)
	{
		if (event == cv::EVENT_LBUTTONDOWN)
		{
			m_bDstPanning = true;
			m_ptDstPanStart = CPoint (x, y);
			m_ptDstPanOrigin = m_ptDstOrigin;
		}
		else if (event == cv::EVENT_MOUSEMOVE && m_bDstPanning)
		{
			// 在窗口外松开收不到 LBUTTONUP，这里兜底结束拖动
			if ((GetAsyncKeyState (VK_LBUTTON) & 0x8000) == 0)
			{
				m_bDstPanning = false;
				return;
			}
			const cv::Point2d ptOld = m_ptDstOrigin;
			m_ptDstOrigin.x = m_ptDstPanOrigin.x - (x - m_ptDstPanStart.x) / m_dDstScale;
			m_ptDstOrigin.y = m_ptDstPanOrigin.y - (y - m_ptDstPanStart.y) / m_dDstScale;
			ClampDstOrigin ();
			if (m_ptDstOrigin != ptOld)   // 完整可见时平移量恒为 0，别白重绘
				RefreshDstView (false);
		}
		else if (event == cv::EVENT_LBUTTONUP)
		{
			m_bDstPanning = false;
		}
		return;
	}

	if (!m_ckMaskErase.GetSafeHwnd ())
		return;
	if (event == cv::EVENT_LBUTTONUP || event == cv::EVENT_RBUTTONUP)
	{
		m_bPainting = false;
		return;
	}
	const bool down = event == cv::EVENT_LBUTTONDOWN || event == cv::EVENT_RBUTTONDOWN;
	const bool move = event == cv::EVENT_MOUSEMOVE;
	if (move && m_bPainting &&
		!(GetAsyncKeyState (VK_LBUTTON) & 0x8000) &&
		!(GetAsyncKeyState (VK_RBUTTON) & 0x8000))
		m_bPainting = false;
	if (down)
		m_bPainting = true;
	if (!m_bPainting || (!down && !move))
		return;
	const double scale = std::max (1e-9, m_dDstScale);
	// 视图坐标 -> 模板图像坐标（需加上当前缩放/平移的可见区域原点）
	const int px = (int)std::lround (x / scale + m_ptDstOrigin.x);
	const int py = (int)std::lround (y / scale + m_ptDstOrigin.y);
	const bool right = (event == cv::EVENT_RBUTTONDOWN) ||
		(event == cv::EVENT_MOUSEMOVE && (GetAsyncKeyState (VK_RBUTTON) & 0x8000));
	const bool erase = right ? false : (m_ckMaskErase.GetCheck () != FALSE);
	if (m_matMask.empty () || m_matMask.size () != m_matDst.size ())
		ResetMaskFull ();
	cv::circle (m_matMask, cv::Point (px, py), BrushRadius (),
		cv::Scalar (erase ? 0 : 255), cv::FILLED);
	++m_nMaskVersion;        // 签名失效：Apply 或 Execute 时会按新 mask 重建
	// mask 改了，nccMatch 模型失效；Apply 或 Execute 时重建。
	m_nccMatchModel = match::nccMatch::NccModel ();
	m_iNccMatchLevelsUsed = 0;
	m_dNccMatchLearnMs = -1.0;
	RefreshDstViewForMask ();
}

void CMatchToolDlg::ReadScaleParams ()
{
	m_iScaleMode = m_cbScaleMode.GetCurSel ();
	if (m_iScaleMode < 0 || m_iScaleMode > 2)
		m_iScaleMode = 0;

	auto readRange = [this](UINT nMin, UINT nMax, UINT nStep, double& dMin, double& dMax,
		double& dStep, double dDefMin, double dDefMax, double dDefStep) {
		dMin = ReadDoubleEdit (nMin, dDefMin);
		dMax = ReadDoubleEdit (nMax, dDefMax);
		dStep = ReadDoubleEdit (nStep, dDefStep);
		if (!(dMin > 0.0 && dMin <= 10.0))
			dMin = dDefMin;
		if (!(dMax > 0.0 && dMax <= 10.0))
			dMax = dDefMax;
		if (dMin > dMax)
			std::swap (dMin, dMax);
		if (!(dStep >= 0.0 && dStep <= 5.0))
			dStep = dDefStep;   // 0 = auto
	};

	readRange (IDC_EDIT_SCALE_SMIN, IDC_EDIT_SCALE_SMAX, IDC_EDIT_SCALE_SSTEP,
		m_dScaleMin, m_dScaleMax, m_dScaleStep, 0.8, 1.2, 0.1);
	readRange (IDC_EDIT_SCALE_RMIN, IDC_EDIT_SCALE_RMAX, IDC_EDIT_SCALE_RSTEP,
		m_dScaleRowMin, m_dScaleRowMax, m_dScaleRowStep, 0.9, 1.1, 0.1);
	readRange (IDC_EDIT_SCALE_CMIN, IDC_EDIT_SCALE_CMAX, IDC_EDIT_SCALE_CSTEP,
		m_dScaleColMin, m_dScaleColMax, m_dScaleColStep, 0.9, 1.1, 0.1);
}

void CMatchToolDlg::UpdateScaleEnabledState ()
{
	const BOOL bHalconShape = (m_iAlgo == 2);
	if (CWnd* pWnd = GetDlgItem (IDC_GROUP_SCALE))
		pWnd->EnableWindow (bHalconShape);

	const bool bScaled = bHalconShape && m_iScaleMode == 1;
	const bool bAniso = bHalconShape && m_iScaleMode == 2;
	const UINT aSLabel[] = {IDC_STATIC_SCALE_SMIN, IDC_STATIC_SCALE_SMAX,
		IDC_STATIC_SCALE_SSTEP};
	const UINT aSEdit[] = {IDC_EDIT_SCALE_SMIN, IDC_EDIT_SCALE_SMAX, IDC_EDIT_SCALE_SSTEP};
	const UINT aRLabel[] = {IDC_STATIC_SCALE_RMIN, IDC_STATIC_SCALE_RMAX,
		IDC_STATIC_SCALE_RSTEP};
	const UINT aREdit[] = {IDC_EDIT_SCALE_RMIN, IDC_EDIT_SCALE_RMAX, IDC_EDIT_SCALE_RSTEP};
	const UINT aCLabel[] = {IDC_STATIC_SCALE_CMIN, IDC_STATIC_SCALE_CMAX,
		IDC_STATIC_SCALE_CSTEP};
	const UINT aCEdit[] = {IDC_EDIT_SCALE_CMIN, IDC_EDIT_SCALE_CMAX, IDC_EDIT_SCALE_CSTEP};
	for (int i = 0; i < 3; ++i)
	{
		if (CWnd* pWnd = GetDlgItem (aSLabel[i]))
			pWnd->EnableWindow (bScaled);
		if (CWnd* pWnd = GetDlgItem (aSEdit[i]))
			pWnd->EnableWindow (bScaled);
		if (CWnd* pWnd = GetDlgItem (aRLabel[i]))
			pWnd->EnableWindow (bAniso);
		if (CWnd* pWnd = GetDlgItem (aREdit[i]))
			pWnd->EnableWindow (bAniso);
		if (CWnd* pWnd = GetDlgItem (aCLabel[i]))
			pWnd->EnableWindow (bAniso);
		if (CWnd* pWnd = GetDlgItem (aCEdit[i]))
			pWnd->EnableWindow (bAniso);
	}
	if (CWnd* pWnd = GetDlgItem (IDC_COMBO_SCALE_MODE))
		pWnd->EnableWindow (bHalconShape);
}

void CMatchToolDlg::OnCbnSelchangeComboScaleMode ()
{
	ReadScaleParams ();
	UpdateScaleEnabledState ();
}

// 標籤文字從 exe 目錄下的 MatchTool.lang 讀，讀不到就用英文預設值。
// 語言下拉框切換時 ChangeLanguage 會再呼叫一次（.lang 目前不存在，
// 所以實際上永遠走預設值，這裡保留同樣的機制以免和其他標籤不一致）。
void CMatchToolDlg::SetShapeParamLabels ()
{
	CString strLan;
	if (m_cbLanSelect.GetCurSel () >= 0)
		m_cbLanSelect.GetLBText (m_cbLanSelect.GetCurSel (), strLan);
	if (strLan.CompareNoCase (L"Chinese (Tranditional)") == 0)
		strLan = L"Chinese_Traditional";
	else if (strLan.CompareNoCase (L"Chinese (Simplified)") == 0)
		strLan = L"Chinese_Simplified";
	else
		strLan = L"English";

	_TCHAR szExe[MAX_PATH] = _T ("");
	GetExeDir (szExe);
	CString strPath (szExe);
	strPath += L"MatchTool.lang";

	struct { UINT nID; LPCWSTR lpszKey, lpszDefault; } aItems[] = {
		{ IDC_GROUP_SHAPE,              L"ShapeModel",   L"Shape Model" },
		{ IDC_STATIC_SHAPE_LEVELS,      L"PyramidLevel", L"Pyramid Level:" },
		{ IDC_STATIC_SHAPE_STEP,        L"AngleStep",    L"Angle Step (deg):" },
		{ IDC_STATIC_SHAPE_CONTRAST,    L"Contrast",     L"Contrast:" },
		{ IDC_STATIC_SHAPE_MINCONTRAST, L"MinContrast",  L"Min Contrast:" },
		{ IDC_STATIC_SHAPE_REDUCTION,   L"Reduction",    L"Reduction:" },
		{ IDC_STATIC_SHAPE_SEARCHLEVEL, L"SearchLevel",  L"Search Level:" },
		{ IDC_GROUP_SEARCH,             L"Search",       L"Search" },
		{ IDC_STATIC_SUBPIXEL,          L"SubPixel",     L"SubPixel:" },
		{ IDC_STATIC_METRIC,            L"Metric",       L"Metric:" },
	};
	_TCHAR szBuf[MAX_PATH];
	for (int i = 0; i < _countof (aItems); ++i)
	{
		GetPrivateProfileString (strLan, aItems[i].lpszKey, aItems[i].lpszDefault,
			szBuf, _MAX_PATH, strPath);
		if (CWnd* pWnd = GetDlgItem (aItems[i].nID))   // 控件建立前可能被呼叫
			pWnd->SetWindowText (szBuf);
	}
}

// 讀編輯框裡的整數；空字串或含非數字字元就回傳預設值。
// 不彈模態提示：這幾個是拿來做實驗的參數，打錯字時靜默回退比彈框順手。
int CMatchToolDlg::ReadIntEdit (UINT nID, int nDefault)
{
	CWnd* pWnd = GetDlgItem (nID);
	if (pWnd == NULL)
		return nDefault;
	CString str;
	pWnd->GetWindowText (str);
	// 去掉首尾空白：wcstol/wcstod 遇到尾部空格会判定为“含非数字”而
	// 静默回退默认值，表现就是"参数改了没生效"。
	str.Trim ();
	if (str.IsEmpty ())
		return nDefault;
	LPCWSTR psz = str;
	WCHAR* pEnd = NULL;
	const long lVal = wcstol (psz, &pEnd, 10);
	if (pEnd == psz || *pEnd != L'\0')
		return nDefault;
	return (int)lVal;
}

double CMatchToolDlg::ReadDoubleEdit (UINT nID, double dDefault)
{
	CWnd* pWnd = GetDlgItem (nID);
	if (pWnd == NULL)
		return dDefault;
	CString str;
	pWnd->GetWindowText (str);
	// 同 ReadIntEdit：容忍尾部空白，避免用户输入 "120 " 时静默回退到 auto。
	str.Trim ();
	if (str.IsEmpty ())
		return dDefault;
	LPCWSTR psz = str;
	WCHAR* pEnd = NULL;
	const double dVal = wcstod (psz, &pEnd);
	if (pEnd == psz || *pEnd != L'\0')
		return dDefault;
	return dVal;
}

// 按界面上的參數建立 Shape 模型；失敗彈提示並回傳 FALSE。
// 層數 / 角度步長 / 對比度 / 抽稀都是**烘進模型裡**的，界面上一改就必須重建，
// 所以這裡記一份參數簽名：沒變就複用模型（Execute 不再每次重建），
// 變了才重建；bForce=true（Create Template 按鈕）無條件重建。
BOOL CMatchToolDlg::TrainShapeModel (bool bForce)
{
	// 界面上的值（超範圍一律回退到預設，避免把明顯不合理的值送進核心）
	m_iShapeLevels = ReadIntEdit (IDC_EDIT_SHAPE_LEVELS, 0);
	if (m_iShapeLevels < 0 || m_iShapeLevels > 5)
		m_iShapeLevels = 0;                       // 0 = 自動
	m_dShapeStepDeg = ReadDoubleEdit (IDC_EDIT_SHAPE_STEP, 0.0);
	if (!(m_dShapeStepDeg >= 0.0 && m_dShapeStepDeg <= 180.0))
		m_dShapeStepDeg = 0.0;                    // 0 = auto（2/R_max）
	m_dShapeContrast = ReadDoubleEdit (IDC_EDIT_SHAPE_CONTRAST, 0.0);
	if (!(m_dShapeContrast >= 0.0))
		m_dShapeContrast = 0.0;                   // 0 = 自動
	m_dShapeMinContrast = ReadDoubleEdit (IDC_EDIT_SHAPE_MINCONTRAST, -1.0);
	if (!std::isfinite (m_dShapeMinContrast))
		m_dShapeMinContrast = -1.0;               // <0 = 自動
	m_iShapeSearchLevels = ReadIntEdit (IDC_EDIT_SHAPE_SEARCHLEVEL, 0);
	if (m_iShapeSearchLevels < 0 || m_iShapeSearchLevels > 5)
		m_iShapeSearchLevels = 0;                 // 0 = 用模型的全部層
	m_iShapeReduction = m_cbShapeReduction.GetCurSel ();
	if (m_iShapeReduction < 0 || m_iShapeReduction > 4)
		m_iShapeReduction = 0;

	// 下拉框的短名 -> match 的 Optimization 檔位
	static const char* kReduce[] = {
		"auto", "none", "point_reduction_low", "point_reduction_medium", "point_reduction_high"
	};
	const char* pszReduce = kReduce[m_iShapeReduction];

	// 參數簽名：跟上次建模時一樣就直接複用模型，Execute 不必每次重建。
	// "Create Template" 按鈕傳 bForce=true，強制重建並重新顯示特徵點。
	CString strSig;
	strSig.Format (L"linemod|%p|%d|%d|%d|%d|%.10g|%.10g|%.10g|%d",
		(void*)m_matDst.data, m_matDst.cols, m_matDst.rows, m_matDst.type (),
		m_iShapeLevels, m_dShapeStepDeg, m_dShapeContrast, m_dShapeMinContrast,
		m_iShapeReduction);
	if (!bForce && m_shapeModel != match::kInvalidModelID && strSig == m_strSigShapeModel)
		return TRUE;

	if (m_shapeModel != match::kInvalidModelID)
	{
		match::ClearShapeModel (m_shapeModel);
		m_shapeModel = match::kInvalidModelID;
	}

	m_strAlgoHint = L"";
	const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now ();
	try
	{
		match::CreateShapeModel (m_matDst, m_iShapeLevels,
			-match::ncc::kPi, 2.0 * match::ncc::kPi, match::deg2rad (m_dShapeStepDeg),
			pszReduce, "use_polarity", m_dShapeContrast, m_dShapeMinContrast,
			&m_shapeModel);
	}
	catch (const std::exception&)
	{
		// 小塊或低對比度的模板在預設閾值下可能選不出特徵點（核心要求每層 >4 個）。
		// 用戶沒指定 Contrast 就降到 20 再試一次；指定了就尊重用戶的值直接報錯，
		// 否則"設了 Contrast 卻被無聲改掉"更難排查。
		if (m_dShapeContrast > 0.0)
		{
			CString strMsg;
			strMsg.Format (L"建模失败（Contrast=%g，%d 层）。\r\n"
				L"可以试试降低 Contrast、减少金字塔层数，或换更大的模板。",
				m_dShapeContrast, m_iShapeLevels);
			AfxMessageBox (strMsg);
			return FALSE;
		}
		try
		{
			match::CreateShapeModel (m_matDst, m_iShapeLevels,
				-match::ncc::kPi, 2.0 * match::ncc::kPi, match::deg2rad (m_dShapeStepDeg),
				pszReduce, "use_polarity", /*Contrast*/20.0, m_dShapeMinContrast,
				&m_shapeModel);
			m_strAlgoHint = L"（已自动降低对比度阈值）";
		}
		catch (const std::exception& e)
		{
			// 最常見的原因是層數太高：最粗一層被縮到十幾像素就選不出特徵了
			// （實測 54x54 只能到 2 層，第 3 層是 13px，必失敗）
			CString strMsg;
			strMsg.Format (L"建模失败：%S\r\n\r\n模板 %dx%d，金字塔 %d 层。\r\n"
				L"层数太高时最粗一层会小到选不出特征点，把它改成 0（自动）试试。",
				e.what (), m_matDst.cols, m_matDst.rows, m_iShapeLevels);
			AfxMessageBox (strMsg);
			return FALSE;
		}
	}
	m_dShapeLearnMs = std::chrono::duration<double, std::milli> (
		std::chrono::steady_clock::now () - t0).count ();

	// 實際用了幾層：層數填 0（自動）時光看輸入框看不出來，這裡問回來給狀態欄顯示
	int iLevels = 0;
	match::GetShapeModelParams (m_shapeModel, &iLevels, NULL, NULL, NULL, NULL, NULL, NULL);
	m_iShapeLevelsUsed = iLevels;

	// 把層數正規化回控件：輸入 9 會被當成 0（自動）處理，寫回去免得看起來像生效了
	CString str;
	str.Format (L"%d", m_iShapeLevels);
	GetDlgItem (IDC_EDIT_SHAPE_LEVELS)->SetWindowText (str);

	m_strSigShapeModel = strSig;     // 記住這次建模的參數，下次沒變就複用
	return TRUE;
}

// 按界面参数建立 HALCON 形状模型。与 TrainShapeModel 一样用参数签名缓存：
// 层数/步长/对比度/抽稀/mask/尺度范围没变就复用模型，变了才重建。
BOOL CMatchToolDlg::TrainShapeMatchModel (bool bForce)
{
	// 与 Linemod 共用右侧 Shape Model 一列的控件，参数语义一一对应：
	//   NumLevels -> CreateParams::numLevels（0 = auto）
	//   Step(deg) -> angleStep（0 = auto，2/R_max）
	//   Contrast  -> contrastLow = contrastHigh（HALCON 单值元组语义；0 = auto）
	//   Reduction -> optimization（auto/none/low/medium/high）
	// Scale Search 一列只在 HALCON 分支使用：None/Scaled/Aniso 决定调用
	// create_shape_model / create_scaled_shape_model / create_aniso_shape_model。
	ReadScaleParams ();
	m_iShapeLevels = ReadIntEdit (IDC_EDIT_SHAPE_LEVELS, 0);
	if (m_iShapeLevels < 0 || m_iShapeLevels > 5)
		m_iShapeLevels = 0;
	m_dShapeStepDeg = ReadDoubleEdit (IDC_EDIT_SHAPE_STEP, 0.0);
	if (!(m_dShapeStepDeg >= 0.0 && m_dShapeStepDeg <= 180.0))
		m_dShapeStepDeg = 0.0;                    // 0 = auto（2/R_max）
	m_dShapeContrast = ReadDoubleEdit (IDC_EDIT_SHAPE_CONTRAST, 0.0);
	if (!(m_dShapeContrast >= 0.0))
		m_dShapeContrast = 0.0;
	m_dShapeMinContrast = ReadDoubleEdit (IDC_EDIT_SHAPE_MINCONTRAST, -1.0);
	if (!std::isfinite (m_dShapeMinContrast))
		m_dShapeMinContrast = -1.0;               // <0 = 自動
	m_iShapeSearchLevels = ReadIntEdit (IDC_EDIT_SHAPE_SEARCHLEVEL, 0);
	if (m_iShapeSearchLevels < 0 || m_iShapeSearchLevels > 5)
		m_iShapeSearchLevels = 0;
	m_iShapeReduction = m_cbShapeReduction.GetCurSel ();
	if (m_iShapeReduction < 0 || m_iShapeReduction > 4)
		m_iShapeReduction = 0;

	static const char* kReduce[] = {
		"auto", "none", "point_reduction_low", "point_reduction_medium", "point_reduction_high"
	};

	// 参数签名：mask 用版本号参与比对（涂刷会 +1），尺度范围也烘进模型。
	CString strSig;
	strSig.Format (L"shapeMatch|%p|%d|%d|%d|%d|%.10g|%.10g|%.10g|%d|%s|%d|"
		L"%.10g|%.10g|%.10g|%.10g|%.10g|%.10g|%.10g|%.10g|%.10g|%d",
		(void*)m_matDst.data, m_matDst.cols, m_matDst.rows, m_matDst.type (),
		m_iShapeLevels, m_dShapeStepDeg, m_dShapeContrast, m_dShapeMinContrast,
		m_iShapeReduction, (LPCTSTR)MetricMode (), m_iScaleMode,
		m_dScaleMin, m_dScaleMax, m_dScaleStep,
		m_dScaleRowMin, m_dScaleRowMax, m_dScaleRowStep,
		m_dScaleColMin, m_dScaleColMax, m_dScaleColStep, m_nMaskVersion);
	if (!bForce && !m_shapeMatchModel.levels.empty () && strSig == m_strSigShapeMatchModel)
		return TRUE;

	match::shapeMatch::CreateParams cp;
	cp.numLevels = m_iShapeLevels;
	cp.angleStart = -match::ncc::kPi;
	cp.angleExtent = 2.0 * match::ncc::kPi;
	cp.angleStep = match::deg2rad (m_dShapeStepDeg);
	cp.optimization = kReduce[m_iShapeReduction];
	cp.metric = (const char*)CStringA (MetricMode ());
	cp.mask = m_matMask;
	cp.contrastLow = 0.0;
	cp.contrastHigh = 0.0;
	cp.minContrast = m_dShapeMinContrast;   // <0 = auto（2.5 × 噪声 RMS），>=0 字面值
	if (m_dShapeContrast > 0.0)
	{
		// HALCON 的单值 Contrast：上下阈值都等于该值（不是 high/2）。
		cp.contrastHigh = m_dShapeContrast;
		cp.contrastLow = m_dShapeContrast;
	}

	// 尺度范围会烘进模型（find_* 只能查创建时登记过的尺度）。
	if (m_iScaleMode == 1)
	{
		cp.scaleMin = m_dScaleMin;
		cp.scaleMax = m_dScaleMax;
		cp.scaleStep = m_dScaleStep;
	}
	else if (m_iScaleMode == 2)
	{
		cp.scaleRowMin = m_dScaleRowMin;
		cp.scaleRowMax = m_dScaleRowMax;
		cp.scaleRowStep = m_dScaleRowStep;
		cp.scaleColMin = m_dScaleColMin;
		cp.scaleColMax = m_dScaleColMax;
		cp.scaleColStep = m_dScaleColStep;
	}

	auto createModel = [&]() -> match::shapeMatch::ShapeModel {
		if (m_iScaleMode == 1)
			return match::shapeMatch::CreateScaledShapeModel (m_matDst, cp);
		if (m_iScaleMode == 2)
			return match::shapeMatch::CreateAnisoShapeModel (m_matDst, cp);
		return match::shapeMatch::CreateShapeModel (m_matDst, cp);
	};

	m_strAlgoHint = L"";
	const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now ();
	try
	{
		m_shapeMatchModel = createModel ();
	}
	catch (const std::exception&)
	{
		// 用户没指定 Contrast 时降到 20 再试一次；指定了就尊重用户的值直接报错
		if (m_dShapeContrast > 0.0)
		{
			CString strMsg;
			strMsg.Format (L"建模失败（Contrast=%g，%d 层）。\r\n"
				L"可以试试降低 Contrast、减少金字塔层数，或换更大的模板。",
				m_dShapeContrast, m_iShapeLevels);
			AfxMessageBox (strMsg);
			return FALSE;
		}
		try
		{
			cp.contrastHigh = 20.0;
			cp.contrastLow = 20.0;
			m_shapeMatchModel = createModel ();
			m_strAlgoHint = L"（已自动降低对比度阈值）";
		}
		catch (const std::exception& e)
		{
			CString strMsg;
			strMsg.Format (L"建模失败：%S\r\n\r\n模板 %dx%d，金字塔 %d 层。\r\n"
				L"层数太高时最粗一层会小到选不出特征点，把它改成 0（自动）试试。",
				e.what (), m_matDst.cols, m_matDst.rows, m_iShapeLevels);
			AfxMessageBox (strMsg);
			return FALSE;
		}
	}
	m_dShapeMatchLearnMs = std::chrono::duration<double, std::milli> (
		std::chrono::steady_clock::now () - t0).count ();
	m_iShapeMatchLevelsUsed = (int)m_shapeMatchModel.levels.size ();

	// 状态栏上标明本次查找是普通 / 均匀缩放 / 行列独立缩放。
	if (m_iScaleMode == 1)
	{
		CString strScale;
		strScale.Format (L" [Scaled %.2f-%.2f]", m_dScaleMin, m_dScaleMax);
		m_strAlgoHint += strScale;
	}
	else if (m_iScaleMode == 2)
	{
		CString strScale;
		strScale.Format (L" [Aniso R %.2f-%.2f, C %.2f-%.2f]", m_dScaleRowMin,
			m_dScaleRowMax, m_dScaleColMin, m_dScaleColMax);
		m_strAlgoHint += strScale;
	}

	CString str;
	str.Format (L"%d", m_iShapeLevels);
	GetDlgItem (IDC_EDIT_SHAPE_LEVELS)->SetWindowText (str);

	m_strSigShapeMatchModel = strSig;    // 记住这次建模的参数，下次没变就复用
	return TRUE;
}

// nccMatch：建 create_ncc_model 的复现模型。参数不在界面上单独暴露，
// 用整圈 360° + 自动角度步长/层数；模型在模板载入或切换算法时建一次。
BOOL CMatchToolDlg::TrainNccMatchModel (bool bForce)
{
	// metric 和 mask 都烘进模型，用参数签名判断是否需要重建。
	CString strSig;
	strSig.Format (L"nccMatch|%p|%d|%d|%d|%s|%d",
		(void*)m_matDst.data, m_matDst.cols, m_matDst.rows, m_matDst.type (),
		(LPCTSTR)MetricMode (), m_nMaskVersion);
	if (!bForce && !m_nccMatchModel.levels.empty () && strSig == m_strSigNccMatchModel)
		return TRUE;

	m_strAlgoHint = L"";
	match::nccMatch::NccCreateParams np;
	np.numLevels = 0;
	np.angleStart = -match::ncc::kPi;
	np.angleExtent = 2.0 * match::ncc::kPi;
	np.angleStep = 0.0;
	np.metric = (const char*)CStringA (MetricMode ());
	np.mask = m_matMask;

	const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now ();
	try
	{
		m_nccMatchModel = match::nccMatch::CreateNccModel (m_matDst, np);
	}
	catch (const std::exception& e)
	{
		CString strMsg;
		strMsg.Format (L"nccMatch 建模失败：%S\r\n\r\n模板 %dx%d。",
			e.what (), m_matDst.cols, m_matDst.rows);
		AfxMessageBox (strMsg);
		return FALSE;
	}
	m_dNccMatchLearnMs = std::chrono::duration<double, std::milli> (
		std::chrono::steady_clock::now () - t0).count ();
	m_iNccMatchLevelsUsed = (int)m_nccMatchModel.levels.size ();
	m_strSigNccMatchModel = strSig;      // 记住这次建模的参数，下次没变就复用
	return TRUE;
}

// NCC（Fastest_Image_Pattern_Matching 内核）：原来内联在 LearnPattern 里，
// 拆出来才能和另外三套算法一样按签名复用模型。
BOOL CMatchToolDlg::TrainNccModel (bool bForce)
{
	CString strSig;
	strSig.Format (L"ncc|%p|%d|%d|%d|%d",
		(void*)m_matDst.data, m_matDst.cols, m_matDst.rows, m_matDst.type (),
		m_iMinReduceArea);
	if (!bForce && m_nccModel != match::kInvalidNccModelID && strSig == m_strSigNccModel)
		return TRUE;

	if (m_nccModel != match::kInvalidNccModelID)
	{
		match::ClearNccModel (m_nccModel);
		m_nccModel = match::kInvalidNccModelID;
	}
	match::CreateNccModel (m_matDst, /*NumLevels*/0,
		-match::ncc::kPi, 2.0 * match::ncc::kPi, /*AngleStep auto*/0.0,
		"use_polarity", &m_nccModel, m_iMinReduceArea);
	m_strSigNccModel = strSig;
	return TRUE;
}

// 按当前算法创建模型（bForce=false 时参数没变就直接复用）。
// shape 三套在自己的 Train* 里处理异常并弹框；NCC 这里兜住。
BOOL CMatchToolDlg::CreateTemplateModel (bool bForce)
{
	if (m_matDst.empty ())
		return FALSE;
	try
	{
		if (m_iAlgo == 1)
			return TrainShapeModel (bForce);
		if (m_iAlgo == 2)
			return TrainShapeMatchModel (bForce);
		if (m_iAlgo == 3)
			return TrainNccMatchModel (bForce);
		return TrainNccModel (bForce);
	}
	catch (const std::exception& e)
	{
		CString strMsg;
		strMsg.Format (L"建模失败：%S", e.what ());
		AfxMessageBox (strMsg);
		return FALSE;
	}
}

void CMatchToolDlg::LearnPattern ()
{
	UpdateData (1);
	if (m_matDst.empty ())
		return;

	m_strAlgoHint = L"";
	// 载入模板 / 切换算法 / 应用 mask 时调用：按当前算法建一次模型。
	// 参数没变（例如只是重新载入同一张模板）时各 Train* 会直接复用。
	CreateTemplateModel (false);

	// 建模结果反映到状态栏（含"降对比度重试"的提示，不做静默兜底）
	CString strPane;
	strPane.Format (L"Algorithm: %s %s", (LPCTSTR)AlgoName (), (LPCTSTR)m_strAlgoHint);
	m_statusBar.SetPaneText (0, strPane);
}

void CMatchToolDlg::OnLoadDst ()
{
	CString szFilter = L"Image Files(*.bmp;*.jpg;*.png)|*.bmp;*.jpg;*.png|All Files(*.*)|*.*||";

	//以Dialog方式開啟檔案
	CFileDialog fd (true, NULL, NULL, OFN_HIDEREADONLY, szFilter, NULL);

	if (fd.DoModal () == IDOK)  //按下OK
	{
		//開啟檔案成功
		CString szFileName = fd.GetPathName (); //取得開啟檔案的全名(包含路徑)

		USES_CONVERSION;

		m_matDst = Read_TCHAR (szFileName.GetBuffer ());
		szFileName.ReleaseBuffer ();
		ResetMaskFull ();

		LoadDst ();
	}
}


void CMatchToolDlg::OnDropFiles (HDROP hDropInfo)
{
	// TODO: 在此加入您的訊息處理常式程式碼和 (或) 呼叫預設值
	int iCount_droppedfile = DragQueryFile (hDropInfo, 0xFFFFFFFF, NULL, 0);
	CRect rectSrc, rectDst;
	::GetWindowRect (GetDlgItem (IDC_STATIC_SRC_VIEW)->m_hWnd, rectSrc);
	::GetWindowRect (GetDlgItem (IDC_STATIC_DST_VIEW)->m_hWnd, rectDst);
	ScreenToClient (rectSrc);
	ScreenToClient (rectDst);
	POINT pointCursor;
	GetCursorPos (&pointCursor);
	ScreenToClient (&pointCursor);
	CPoint ptCursor (pointCursor);

	for (int i = 0; i < iCount_droppedfile; i++)
	{
		wchar_t filepath[MAX_PATH] = { 0 };
		if (DragQueryFile (hDropInfo, i, filepath, MAX_PATH) > 0)
		{
			CString cstrFile = filepath;

			_TCHAR szPath[MAX_PATH];
			_TCHAR szDrv[_MAX_DRIVE] = _T ("");//C: or D:
			_TCHAR szDir[_MAX_DIR] = _T ("");//資料夾
			_TCHAR szName[_MAX_FNAME] = _T ("");//檔名
			_TCHAR szExt[_MAX_EXT] = _T ("");//副檔名
			//swprintf (szPath, _MAX_PATH, L"%hs", cstrFile);
			_tsplitpath_s (filepath, szDrv, _MAX_DRIVE, szDir, _MAX_DIR, szName, _MAX_FNAME, szExt, _MAX_EXT);
			_stprintf_s (szPath, MAX_PATH, _T ("%s%s%s"), szDrv, szDir, szName);
			CString cstrFileName (szPath);
			if (rectSrc.PtInRect (pointCursor))
			{
				m_matSrc = Read_TCHAR (cstrFile.GetBuffer ());
				cstrFile.ReleaseBuffer ();
				LoadSrc ();
			}
			else if (rectDst.PtInRect (pointCursor))
			{
				m_matDst = Read_TCHAR (cstrFile.GetBuffer ());
				cstrFile.ReleaseBuffer ();
				ResetMaskFull ();
				LoadDst ();
			}
		}
	}
	CDialogEx::OnDropFiles (hDropInfo);
}


void CMatchToolDlg::OnMouseMove (UINT nFlags, CPoint point)
{
	// TODO: 在此加入您的訊息處理常式程式碼和 (或) 呼叫預設值
	POINT pointCursor;
	GetCursorPos (&pointCursor);
	ScreenToClient (&pointCursor);
	CPoint ptCursor (pointCursor);

	CDialogEx::OnMouseMove (nFlags, point);
}

void CMatchToolDlg::PumpMessages ()
{
	MSG msg;

	if (PeekMessage (&msg, NULL, 0, 0, PM_REMOVE))
	{
		if (!IsDialogMessage (&msg))
		{
			TranslateMessage (&msg);
			DispatchMessage (&msg);
		}
	}
}
bool GetExeDir (_TCHAR* psz)
{
	if (!psz)
		return false;

	_TCHAR sz[MAX_PATH] = _T ("");
	GetModuleFileName (NULL, sz, MAX_PATH);

	_TCHAR szDrv[_MAX_DRIVE] = _T ("");
	_TCHAR szDir[_MAX_DIR] = _T ("");
	_TCHAR szName[_MAX_FNAME] = _T ("");
	_TCHAR szExt[_MAX_EXT] = _T ("");
	_tsplitpath_s (sz, szDrv, _MAX_DRIVE, szDir, _MAX_DIR, szName, _MAX_FNAME, szExt, _MAX_EXT);

	_stprintf_s (psz, MAX_PATH, _T ("%s%s"), szDrv, szDir);

	return true;
}
void CMatchToolDlg::ChangeLanguage (CString strLan)
{
	if (strLan.CompareNoCase (L"Chinese (Tranditional)") == 0)
		strLan = L"Chinese_Traditional";
	else if (strLan.CompareNoCase (L"Chinese (Simplified)") == 0)
		strLan = L"Chinese_Simplified";
	else
		strLan = L"English";

	_TCHAR szExe[MAX_PATH] = _T ("");
	GetExeDir (szExe);
	CString strLanPath (szExe);
	strLanPath += L"MatchTool.lang";

	_TCHAR szBuf[MAX_PATH];

	GetPrivateProfileString (strLan, L"ImageMatchTool", L"Image Match Tool", szBuf, _MAX_PATH, strLanPath);
	SetWindowText (szBuf);

	GetPrivateProfileString (strLan, L"File", L"File", szBuf, _MAX_PATH, strLanPath);
	m_Menu.ModifyMenuW (0, MF_BYPOSITION | MF_STRING, 0, szBuf);
	CMenu *pSubMenu = m_Menu.GetSubMenu (0);
	int iMenuItemCount = pSubMenu->GetMenuItemCount ();
	for (int i = 0; i < iMenuItemCount; i++)
		pSubMenu->DeleteMenu (0, MF_BYPOSITION);
	GetPrivateProfileString (strLan, L"ReadSourceImage", L"Read Source Image", szBuf, _MAX_PATH, strLanPath);
	pSubMenu->InsertMenuW (0, MF_BYPOSITION | MF_STRING, ID_LOAD_SRC, szBuf);
	GetPrivateProfileString (strLan, L"ReadDstImage", L"Read Dst Image", szBuf, _MAX_PATH, strLanPath);
	pSubMenu->InsertMenuW (1, MF_BYPOSITION | MF_STRING, ID_LOAD_DST, szBuf);


	GetPrivateProfileString (strLan, L"ParameterSetting", L"Parameter Setting", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_GROUP_PARAMS)->SetWindowText (szBuf);
	GetPrivateProfileString (strLan, L"TargetNumber", L"Target Number:", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_STATIC_MAX_POS)->SetWindowText (szBuf);

	GetPrivateProfileString (strLan, L"MaxOverLapRatio", L"Max OverLap Ratio:", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_STATIC_MAX_OVERLAP)->SetWindowText (szBuf);
	GetPrivateProfileString (strLan, L"Score(Similarity)", L"Score (Similarity):", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_STATIC_SCORE)->SetWindowText (szBuf);
	GetPrivateProfileString (strLan, L"ToleranceAngle", L"Tolerance Angle:", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_STATIC_TOLERANCE_ANGLE)->SetWindowText (szBuf);
	GetPrivateProfileString (strLan, L"MinReducedArea", L"Min Reduced Area", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_STATIC_MIN_REDUCE_AREA)->SetWindowText (szBuf);
	GetPrivateProfileString (strLan, L"Execute", L"Execute", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_BUTTON_EXECUTE)->SetWindowText (szBuf);
	GetPrivateProfileString (strLan, L"Language", L"Language:", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_STATIC_LANGUAGE)->SetWindowText (szBuf);
	GetPrivateProfileString (strLan, L"SubPixel", L"SubPixel:", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_CHECK_SUBPIXEL)->SetWindowText (szBuf);

	GetPrivateProfileString (strLan, L"Index", L"Index", szBuf, _MAX_PATH, strLanPath);
	m_strLanIndex = szBuf;
	GetPrivateProfileString (strLan, L"Score", L"Score", szBuf, _MAX_PATH, strLanPath);
	m_strLanScore = szBuf;
	GetPrivateProfileString (strLan, L"Angle(deg)", L"Angle (deg)", szBuf, _MAX_PATH, strLanPath);
	m_strLanAngle = szBuf;
	GetPrivateProfileString (strLan, L"PosX", L"PosX", szBuf, _MAX_PATH, strLanPath);
	m_strLanPosX = szBuf;
	GetPrivateProfileString (strLan, L"PosY", L"PosY", szBuf, _MAX_PATH, strLanPath);
	m_strLanPosY = szBuf;
	GetPrivateProfileString (strLan, L"ExecutionTime", L"Execution Time", szBuf, _MAX_PATH, strLanPath);
	m_strLanExecutionTime = szBuf;
	GetPrivateProfileString (strLan, L"SourceImageSize", L"Source Image Size", szBuf, _MAX_PATH, strLanPath);
	m_strLanSourceImageSize = szBuf;
	GetPrivateProfileString (strLan, L"DstImageSize", L"Dst Image Size", szBuf, _MAX_PATH, strLanPath);
	m_strLanDstImageSize = szBuf;
	GetPrivateProfileString (strLan, L"PixelPos", L"Pixel Pos", szBuf, _MAX_PATH, strLanPath);
	m_strLanPixelPos = szBuf;
	GetPrivateProfileString (strLan, L"Num", L"Num:", szBuf, _MAX_PATH, strLanPath);
	GetDlgItem (IDC_STATIC_NUM)->SetWindowText (szBuf);

	m_statusBar.SetPaneText (0, m_strLanExecutionTime);
	m_statusBar.SetPaneText (1, m_strLanSourceImageSize);
	m_statusBar.SetPaneText (2, m_strLanDstImageSize);
	m_statusBar.SetPaneText (3, m_strLanPixelPos);

	for (int i = 0; i < 5; i++)
	{
		LVCOLUMN lvCol;
		::ZeroMemory ((void *)&lvCol, sizeof (LVCOLUMN));
		lvCol.mask = LVCF_TEXT;
		m_listMsg.GetColumn (i, &lvCol);
		 CString str = (i == 0) ? m_strLanIndex :
			i == 1 ? m_strLanScore : 
			i == 2 ? m_strLanAngle :
			i == 3 ? m_strLanPosX : m_strLanPosY;
		 lvCol.pszText = (LPWSTR)(LPCWSTR)str;
		m_listMsg.SetColumn (i, &lvCol);
	}

	// Shape 參數列的標籤是動態建立、不在 .rc 裡的，要在這裡個別處理
	SetShapeParamLabels ();
}
// 回车键的处理：本对话框没有 IDOK 按钮，CDialogEx 的默认实现会 EndDialog(IDOK)，
// 于是"在数值框里敲回车"会让整个程序直接退出。这里改成回车等同于点 Execute。
void CMatchToolDlg::OnOK ()
{
	OnBnClickedButtonExecute ();
}

void CMatchToolDlg::OnBnClickedButtonExecute ()
{
	Match ();
	return;
}

// “Create Template”：按当前算法强制重建模型，并在模板图上叠加特征点。
// 之后 Execute 只要参数没变就直接复用这份模型（见 CreateTemplateModel 的签名检查）。
void CMatchToolDlg::OnBnClickedButtonCreateTemplate ()
{
	if (m_matDst.empty ())
	{
		AfxMessageBox (L"请先载入模板图（Template）");
		return;
	}
	if (!CreateTemplateModel (/*bForce*/ true))
		return;   // 具体失败原因在 Train* 里已经弹过框

	m_bShowTemplatePoints = true;
	RefreshDstView (false);   // 重画模板图 + 特征点（不会再触发建模）

	CString strPane;
	if (m_iAlgo == 0)
	{
		strPane.Format (L"Template created: NCC (no feature points)");
	}
	else if (m_iAlgo == 1)
	{
		strPane.Format (L"Template created: Shape, %d levels, %d ms",
			m_iShapeLevelsUsed, (int)m_dShapeLearnMs);
	}
	else if (m_iAlgo == 2)
	{
		const int nPts = m_shapeMatchModel.levels.empty ()
			? 0 : (int)m_shapeMatchModel.levels[0].points.size ();
		strPane.Format (L"Template created: shapeMatch, %d levels, %d pts, %d ms",
			m_iShapeMatchLevelsUsed, nPts, (int)m_dShapeMatchLearnMs);
	}
	else
	{
		strPane.Format (L"Template created: nccMatch, %d levels (no feature points)",
			m_iNccMatchLevelsUsed);
	}
	m_statusBar.SetPaneText (0, strPane);
}
BOOL CMatchToolDlg::Match ()
{
	// 早退一律给出原因：静默返回会让界面看起来"没反应"（既没结果也没耗时），
	// 排查时无从下手
	if (m_matSrc.empty () || m_matDst.empty ())
	{
		AfxMessageBox (L"请先载入模板图（Template）与原图（Source）");
		m_statusBar.SetPaneText (0, m_strLanExecutionTime);
		return FALSE;
	}
	if ((m_matDst.cols < m_matSrc.cols && m_matDst.rows > m_matSrc.rows) || (m_matDst.cols > m_matSrc.cols && m_matDst.rows < m_matSrc.rows))
	{
		AfxMessageBox (L"模板与原图的宽高关系不对（一个更宽一个更高），请检查是否载反了");
		return FALSE;
	}
	if (m_matDst.size ().area () > m_matSrc.size ().area ())
	{
		AfxMessageBox (L"模板比搜索图还大");
		return FALSE;
	}
	UpdateData (1);

	// ---------------- 角度区间（弧度，逆时针为正；最多两段） ----------------
	std::vector<std::pair<double, double> > vecRanges;   // (start, extent)
	if (m_bToleranceRange)
	{
		// 双区间模式
		vecRanges.push_back (std::make_pair (m_dTolerance1 * match::ncc::kDeg2Rad,
			(m_dTolerance2 - m_dTolerance1) * match::ncc::kDeg2Rad));
		vecRanges.push_back (std::make_pair (m_dTolerance3 * match::ncc::kDeg2Rad,
			(m_dTolerance4 - m_dTolerance3) * match::ncc::kDeg2Rad));
	}
	else
	{
		// ±Tolerance：单段区间 [-tol, +tol]
		const double dTolRad = m_dToleranceAngle * match::ncc::kDeg2Rad;
		vecRanges.push_back (std::make_pair (-dTolRad, 2.0 * dTolRad));
	}

	// [-180,0] + [0,180] → 一次整圈查询；只有真正不连续的区间才查两次。
	vecRanges = MergeAngleRanges (std::move (vecRanges));

	const bool bSubPixel = (m_bSubPixel.GetCheck () != FALSE);
	const CStringA strSubPixelA (SubPixelMode ());
	const bool bDebug = (m_bDebugMode != FALSE);
	const bool bBitwiseNot = (m_ckBitwiseNot.GetCheck () != FALSE);
	const int iTemplW = m_matDst.cols, iTemplH = m_matDst.rows;

	// 取反图只用于调试窗口显示（NCC 的取反在算法内部完成）
	m_matInvertedSrc = Mat ();
	if (bBitwiseNot)
		bitwise_not (m_matSrc, m_matInvertedSrc);

	Mat matTopLevel;                      // NCC 调试图：顶层搜索图
	std::vector<match::NccCandidate> vecTopCand;

	m_vecSingleTargetData.clear ();
	// 建模放在计时之外：状态栏那格要报的是"查找"耗时，建模耗时单独显示。
	// CreateTemplateModel 内部按参数签名判断：点过 Create Template 且参数没改
	// 就直接复用模型，不再每次 Execute 都重新建模。
	if (!CreateTemplateModel (false))
		return FALSE;
	const auto tStart = std::chrono::steady_clock::now ();
	try
	{
		if (m_iAlgo == 1)
		{
			// ---------------- 形状匹配（Linemod） ----------------
			// 界面用 ±Tolerance 表达单段区间；双区间模式就查两次再按分数合并
			for (size_t r = 0; r < vecRanges.size (); r++)
			{
				std::vector<double> vecRow, vecCol, vecAngle, vecScore;
				match::FindShapeModel (m_matSrc, m_shapeModel,
					vecRanges[r].first, vecRanges[r].second,
					m_dScore, m_iMaxPos, m_dMaxOverlap,
					bSubPixel ? "least_squares" : "none",
					m_iShapeSearchLevels, /*Greediness*/0.0,
					&vecRow, &vecCol, &vecAngle, &vecScore);
				for (size_t i = 0; i < vecRow.size (); i++)
					m_vecSingleTargetData.push_back (BuildShapeResult (
						vecRow[i], vecCol[i], match::rad2deg (vecAngle[i]), vecScore[i],
						iTemplW, iTemplH));
			}
			// 两段区间按分数合并后截断。各段内部的重叠抑制由单次调用负责，
			// 跨区间的重复（同一目标在两段角度都命中）在这里补一次。
			std::stable_sort (m_vecSingleTargetData.begin (), m_vecSingleTargetData.end (),
				[] (const match::NccMatch& a, const match::NccMatch& b) { return a.score > b.score; });
			if (vecRanges.size () > 1)
				SuppressOverlap (m_vecSingleTargetData, m_dMaxOverlap);
			if (m_iMaxPos > 0 && (int)m_vecSingleTargetData.size () > m_iMaxPos)
				m_vecSingleTargetData.resize (m_iMaxPos);
		}
		else if (m_iAlgo == 2)
		{
			// ---------------- 形状匹配（HALCON 20.11 复现） ----------------
			// 与 Linemod 分支一样，双区间就查两次再按分数合并。
			// Scale Search 模式决定调用 find_shape_model / find_scaled_shape_model /
			// find_aniso_shape_model；尺度范围与建模时一致。
			for (size_t r = 0; r < vecRanges.size (); r++)
			{
				std::vector<match::shapeMatch::Match> vecRes;
				if (m_iScaleMode == 1)
				{
					vecRes = match::shapeMatch::FindScaledShapeModel (
						m_matSrc, m_shapeMatchModel,
						vecRanges[r].first, vecRanges[r].second,
						m_dScaleMin, m_dScaleMax,
						m_dScore, m_iMaxPos, m_dMaxOverlap,
						(const char*)strSubPixelA,
						m_iShapeSearchLevels, /*Greediness*/0.9);
				}
				else if (m_iScaleMode == 2)
				{
					vecRes = match::shapeMatch::FindAnisoShapeModel (
						m_matSrc, m_shapeMatchModel,
						vecRanges[r].first, vecRanges[r].second,
						m_dScaleRowMin, m_dScaleRowMax,
						m_dScaleColMin, m_dScaleColMax,
						m_dScore, m_iMaxPos, m_dMaxOverlap,
						(const char*)strSubPixelA,
						m_iShapeSearchLevels, /*Greediness*/0.9);
				}
				else
				{
					vecRes = match::shapeMatch::FindShapeModel (
						m_matSrc, m_shapeMatchModel,
						vecRanges[r].first, vecRanges[r].second,
						m_dScore, m_iMaxPos, m_dMaxOverlap,
						(const char*)strSubPixelA,
						m_iShapeSearchLevels, /*Greediness*/0.9);
				}
				for (size_t i = 0; i < vecRes.size (); ++i)
				{
					// 画出来的矩形用缩放后的模板尺寸：行尺度作用在高度上，
					// 列尺度作用在宽度上（HALCON 的 scaleRow/scaleCol 语义）。
					double dW = iTemplW, dH = iTemplH;
					double dScaleRow = 1.0, dScaleCol = 1.0;
					if (m_iScaleMode == 1)
					{
						dScaleRow = dScaleCol = vecRes[i].scale;
						dW = iTemplW * dScaleCol;
						dH = iTemplH * dScaleRow;
					}
					else if (m_iScaleMode == 2)
					{
						dScaleRow = vecRes[i].scaleRow;
						dScaleCol = vecRes[i].scaleCol;
						dW = iTemplW * dScaleCol;
						dH = iTemplH * dScaleRow;
					}
					m_vecSingleTargetData.push_back (BuildShapeResult (
						vecRes[i].row, vecRes[i].col, match::rad2deg (vecRes[i].angle),
						vecRes[i].score, (int)std::lround (dW), (int)std::lround (dH),
						dScaleRow, dScaleCol));
				}
			}
			std::stable_sort (m_vecSingleTargetData.begin (), m_vecSingleTargetData.end (),
				[] (const match::NccMatch& a, const match::NccMatch& b) { return a.score > b.score; });
			if (vecRanges.size () > 1)
				SuppressOverlap (m_vecSingleTargetData, m_dMaxOverlap);
			if (m_iMaxPos > 0 && (int)m_vecSingleTargetData.size () > m_iMaxPos)
				m_vecSingleTargetData.resize (m_iMaxPos);
		}
		else if (m_iAlgo == 3)
		{
			// ---------------- nccMatch（create/find_ncc_model 复现） ----------------
			// 与 Shape 一样按角度区间调用；默认两段会先合并成一次整圈。
			for (size_t r = 0; r < vecRanges.size (); r++)
			{
				std::vector<match::nccMatch::NccMatch> vecRes = match::nccMatch::FindNccModel (
					m_matSrc, m_nccMatchModel,
					vecRanges[r].first, vecRanges[r].second,
					m_dScore, m_iMaxPos, m_dMaxOverlap,
					(const char*)strSubPixelA, /*NumLevels*/0);
				for (size_t i = 0; i < vecRes.size (); ++i)
					m_vecSingleTargetData.push_back (BuildShapeResult (
						vecRes[i].row, vecRes[i].col, match::rad2deg (vecRes[i].angle),
						vecRes[i].score, iTemplW, iTemplH));
			}
			std::stable_sort (m_vecSingleTargetData.begin (), m_vecSingleTargetData.end (),
				[] (const match::NccMatch& a, const match::NccMatch& b) { return a.score > b.score; });
			if (vecRanges.size () > 1)
				SuppressOverlap (m_vecSingleTargetData, m_dMaxOverlap);
			if (m_iMaxPos > 0 && (int)m_vecSingleTargetData.size () > m_iMaxPos)
				m_vecSingleTargetData.resize (m_iMaxPos);
		}
		else
		{
			// ---------------- NCC ----------------
			match::NccMatchOptions opt;
			opt.range_count = (int)vecRanges.size ();
			for (size_t r = 0; r < vecRanges.size () && r < 2; r++)
			{
				opt.angle_range_deg[r][0] = vecRanges[r].first * match::ncc::kRad2Deg;
				opt.angle_range_deg[r][1] =
					(vecRanges[r].first + vecRanges[r].second) * match::ncc::kRad2Deg;
			}
			opt.min_score = m_dScore;
			opt.num_matches = m_iMaxPos;
			opt.max_overlap = m_dMaxOverlap;
			opt.sub_pixel = bSubPixel ? "least_squares" : "none";
			opt.stop_layer = m_bStopLayer1 ? 1 : 0;      // FastMode：只搜到第 2 层
			opt.use_simd = (m_ckSIMD.GetCheck () != FALSE);
			opt.bitwise_not_src = bBitwiseNot;
			opt.collect_debug = bDebug;
			match::FindNccModelEx (m_matSrc, m_nccModel, opt, &m_vecSingleTargetData,
				&matTopLevel, &vecTopCand);
		}
	}
	catch (const std::exception& e)
	{
		CString strMsg;
		strMsg.Format (L"匹配失败：%S", e.what ());
		AfxMessageBox (strMsg);
		return FALSE;
	}
	const double dElapsedMs = std::chrono::duration<double, std::milli> (
		std::chrono::steady_clock::now () - tStart).count ();

	// ---------------- 结果展示 ----------------
	// Shape 顺便报出"实际用了几层"和建模耗时：层数填 0（自动）时输入框看不出
	// 最后是几层（实测 54x54 -> 2 层、600x600 -> 3 层），调参数时这两个数最有用。
	if (m_iAlgo == 1)
	{
		m_strExecureTime.Format (L"%s : %d ms  |  Lv %d, learn %d ms",
			m_strLanExecutionTime, (int)dElapsedMs, m_iShapeLevelsUsed, (int)m_dShapeLearnMs);
	}
	else if (m_iAlgo == 2)
	{
		// 报出 L0 模型点数：调 Contrast 时点数会立刻变化，用来确认参数确实
		// 进了建模（也便于和 HALCON 的模型点数对照）。
		const int nPts0 = m_shapeMatchModel.levels.empty ()
			? 0
			: (int)m_shapeMatchModel.levels[0].points.size ();
		m_strExecureTime.Format (L"%s : %d ms  |  Lv %d, pts %d, learn %d ms",
			m_strLanExecutionTime, (int)dElapsedMs, m_iShapeMatchLevelsUsed, nPts0,
			(int)m_dShapeMatchLearnMs);
	}
	else if (m_iAlgo == 3)
	{
		m_strExecureTime.Format (L"%s : %d ms  |  Lv %d, learn %d ms",
			m_strLanExecutionTime, (int)dElapsedMs, m_iNccMatchLevelsUsed, (int)m_dNccMatchLearnMs);
	}
	else
	{
		m_strExecureTime.Format (L"%s : %d ms", m_strLanExecutionTime, (int)dElapsedMs);
	}
	m_statusBar.SetPaneText (0, m_strExecureTime);

	// 反相调试窗口（原来的取反分支）
	if (!m_matInvertedSrc.empty ())
	{
		imshow ("1", m_matInvertedSrc);
		moveWindow ("1", 0, 0);
	}

	// 起始层候选框（原来的 m_bDebugMode 调试块；只有 NCC 侧会给出候选）
	if (bDebug && !matTopLevel.empty ())
	{
		const int iDebugScale = 2;
		Mat matShow, matResize;
		resize (matTopLevel, matResize, matTopLevel.size () * iDebugScale);
		cvtColor (matResize, matShow, COLOR_GRAY2BGR);
		string str = format ("Toplayer, Candidate:%d", (int)vecTopCand.size ());
		vector<Point2f> vec;
		for (size_t i = 0; i < vecTopCand.size (); i++)
		{
			const double dRAngle = vecTopCand[i].angle_deg * match::ncc::kDeg2Rad;
			Point2f ptLT (vecTopCand[i].pt.x, vecTopCand[i].pt.y);
			Point2f ptRT (ptLT.x + (float)(iTemplW * cos (dRAngle)), ptLT.y - (float)(iTemplW * sin (dRAngle)));
			Point2f ptLB (ptLT.x + (float)(iTemplH * sin (dRAngle)), ptLT.y + (float)(iTemplH * cos (dRAngle)));
			Point2f ptRB (ptRT.x + (float)(iTemplH * sin (dRAngle)), ptRT.y + (float)(iTemplH * cos (dRAngle)));
			line (matShow, ptLT * iDebugScale, ptLB * iDebugScale, Scalar (0, 255, 0));
			line (matShow, ptLB * iDebugScale, ptRB * iDebugScale, Scalar (0, 255, 0));
			line (matShow, ptRB * iDebugScale, ptRT * iDebugScale, Scalar (0, 255, 0));
			line (matShow, ptRT * iDebugScale, ptLT * iDebugScale, Scalar (0, 255, 0));
			circle (matShow, ptLT * iDebugScale, 1, Scalar (0, 0, 255));
			vec.push_back (ptLT * iDebugScale);
			vec.push_back (ptRT * iDebugScale);
			vec.push_back (ptLB * iDebugScale);
			vec.push_back (ptRB * iDebugScale);
			string strText = format ("%d", (int)i);
			putText (matShow, strText, ptLT * iDebugScale, FONT_HERSHEY_PLAIN, 1, Scalar (0, 255, 0));
		}
		cvNamedWindow (str.c_str (), 0x10000000);
		imshow (str, matShow);
	}

	m_listMsg.DeleteAllItems ();
	const int iMatchSize = (int)m_vecSingleTargetData.size ();
	if (iMatchSize == 0)
	{
		// 0 个结果不是错误，但界面要如实反映：清表格、计数归零、重画
		m_strTotalNum.Format (L"%d", 0);
		UpdateData (FALSE);
		m_bShowResult = FALSE;
		RefreshSrcView ();
		return FALSE;
	}

	for (int i = 0; i < iMatchSize; i++)
		OutputRoi (m_vecSingleTargetData[i]);

	for (int i = 0; i < iMatchSize; i++)
	{
		const match::NccMatch& resItem = m_vecSingleTargetData[i];
		CString str (L"");
		m_listMsg.InsertItem (i, str);
		m_listMsg.SetCheck (i);
		str.Format (L"%d", i);
		m_listMsg.SetItemText (i, SUBITEM_INDEX, str);
		str.Format (L"%.3f", resItem.score);
		m_listMsg.SetItemText (i, SUBITEM_SCORE, str);
		str.Format (L"%.3f", resItem.angle_deg);
		m_listMsg.SetItemText (i, SUBITEM_ANGLE, str);
		str.Format (L"%.3f", resItem.column);
		m_listMsg.SetItemText (i, SUBITEM_POS_X, str);
		str.Format (L"%.3f", resItem.row);
		m_listMsg.SetItemText (i, SUBITEM_POS_Y, str);

		// scaled/aniso 结果直接填真实尺度；NCC / Linemod 为 1。
		str.Format (L"%.4f", resItem.scale_row);
		m_listMsg.SetItemText (i, SUBITEM_SCALE_R, str);
		str.Format (L"%.4f", resItem.scale_col);
		m_listMsg.SetItemText (i, SUBITEM_SCALE_C, str);
	}
	m_strTotalNum.Format (L"%d", iMatchSize);
	UpdateData (FALSE);
	m_bShowResult = TRUE;

	RefreshSrcView ();

	return (BOOL)iMatchSize;
}

void CMatchToolDlg::OutputRoi (const match::NccMatch& res)
{
	if (!m_ckOutputROI.GetCheck ())
		return;

	// 输出到 exe 目录下的 Roi\（原来写死了作者机器上的桌面路径）
	TCHAR szExe[MAX_PATH] = _T ("");
	GetExeDir (szExe);
	CString strDir (szExe);
	strDir += L"Roi";
	::CreateDirectory (strDir, nullptr);

	Rect rect ((int)res.corners[0].x, (int)res.corners[0].y,
		(int)(res.corners[2].x - res.corners[0].x), (int)(res.corners[2].y - res.corners[0].y));
	if (rect.x < 0 || rect.y < 0 || rect.br ().x > m_matSrc.cols || rect.br ().y > m_matSrc.rows)
		return;

	for (int i = 1; i < 50; i++)
	{
		CString strName;
		strName.Format (L"%s\\roi%d.bmp", (LPCTSTR)strDir, i);
		if (::PathFileExists (strName))
			continue;
		imwrite ((LPCSTR)CStringA (strName), m_matSrc (rect));
		break;
	}
}
LRESULT CMatchToolDlg::OnShowMSG (WPARAM wMSGPointer, LPARAM lIsShowTime)
{
	CString* pMSG = (CString*)wMSGPointer;
	CString strNum;
	CString strTime;
	time_t timep;
	struct tm p;
	CRect rc;
	int item;
	int index = pMSG->Find (_T ("\n"));

	time (&timep);
	localtime_s (&p, &timep);
	strTime.Format (_T ("%02d/%02d %02d:%02d:%02d"), p.tm_mon + 1, p.tm_mday, p.tm_hour, p.tm_min, p.tm_sec);

	int iRowCount = m_listMsg.GetItemCount ();
	m_iMessageCount++;
	strNum.Format (_T ("%d"), m_iMessageCount);

	m_listMsg.InsertItem (iRowCount, strNum);
	if (index != -1)
	{
		m_listMsg.SetItemText (iRowCount, 1, pMSG->Left (index));
		if (lIsShowTime)
			m_listMsg.SetItemText (iRowCount, 2, strTime);

		m_listMsg.InsertItem (iRowCount + 1, _T (""));
		m_listMsg.SetItemText (iRowCount + 1, 1, pMSG->Right (pMSG->GetLength () - index - 1));
	}
	else
	{
		m_listMsg.SetItemText (iRowCount, 1, *pMSG);
		if (lIsShowTime)
			m_listMsg.SetItemText (iRowCount, 2, strTime);
	}

	//滾輪自動移動最下方
	item = m_listMsg.GetTopIndex ();
	m_listMsg.GetItemRect (item, rc, LVIR_BOUNDS);
	CSize sz (0, (m_iMessageCount - item) * rc.Height ());
	m_listMsg.Scroll (sz);



	return 0;
}

void CMatchToolDlg::LoadSrc ()
{
	CRect rectSrc;
	::GetWindowRect (GetDlgItem (IDC_STATIC_SRC_VIEW)->m_hWnd, rectSrc);
	double dScaleX = rectSrc.Width () / (double)m_matSrc.cols;
	double dScaleY = rectSrc.Height () / (double)m_matSrc.rows;
	m_dSrcScale = min (dScaleX, dScaleY);
	m_dNewScale = m_dSrcScale;
	m_bShowResult = FALSE;
	m_iScaleTimes = 0;
	//防止顯示不同比例圖片時DC殘留
	CWnd* pWnd = GetDlgItem (IDC_STATIC_SRC_VIEW);
	pWnd->GetClientRect (&rectSrc);//得到控件客户端区域坐标
	pWnd->ClientToScreen (rectSrc);//将区域坐标由 控件客户区转成对话框区
	this->ScreenToClient (rectSrc); //将区域坐标由 对话框区转成对话框客户区坐标
	InvalidateRect (rectSrc);
	//防止顯示不同比例圖片時DC殘留

	//Scroll Bar
	m_hScrollBar.SetScrollPos (0);
	m_vScrollBar.SetScrollPos (0);
	RefreshSrcView ();
	CString strSize;
	strSize.Format (L"%s : %d X %d", m_strLanSourceImageSize, m_matSrc.cols, m_matSrc.rows);
	m_statusBar.SetPaneText (1, strSize);
	
	//Test
	//double d1 = clock ();
	//Mat matResult;
	//matchTemplate (m_matSrc, m_matDst, matResult, CV_TM_CCORR);
	//double d2 = clock ();

	////From ImageShop
	//matResult.create (m_matSrc.rows - m_matDst.rows + 1,
	//	m_matSrc.cols - m_matDst.cols + 1, CV_32FC1);
	//matResult.setTo (0);
	//cv::Mat& matTemplate = m_matDst;

	//int  t_r_end = matTemplate.rows, t_r = 0;
	//for (int r = 0; r < matResult.rows; r++)
	//{
	//	float* r_matResult = matResult.ptr<float> (r);
	//	uchar* r_source = m_matSrc.ptr<uchar> (r);
	//	uchar* r_template, *r_sub_source;
	//	for (int c = 0; c < matResult.cols; ++c, ++r_matResult, ++r_source)
	//	{
	//		r_template = matTemplate.ptr<uchar> ();
	//		r_sub_source = r_source;
	//		for (t_r = 0; t_r < t_r_end; ++t_r, r_sub_source += m_matSrc.cols, r_template += matTemplate.cols)
	//		{
	//			*r_matResult = *r_matResult + IM_Conv_SIMD (r_template, r_sub_source, matTemplate.cols);
	//		}
	//	}
	//}
	//double d3 = clock ();

	//double d = (d3 - d2) / (d2 - d1);
	//CString str; str.Format (L"%.3f", d); AfxMessageBox (str);
	//
}

void CMatchToolDlg::LoadDst ()
{
	if (m_matDst.empty ())
		return;
	if (m_matMask.empty () || m_matMask.size () != m_matDst.size ())
		ResetMaskFull ();
	// 模板变了，四套模型全部失效；当前算法由 RefreshDstView -> LearnPattern
	// 立即重建，其它算法在切换时按"模型为空"再建，避免拿旧模板的模型去搜新图。
	if (m_nccModel != match::kInvalidNccModelID)
	{
		match::ClearNccModel (m_nccModel);
		m_nccModel = match::kInvalidNccModelID;
	}
	if (m_shapeModel != match::kInvalidModelID)
	{
		match::ClearShapeModel (m_shapeModel);
		m_shapeModel = match::kInvalidModelID;
	}
	m_shapeMatchModel = match::shapeMatch::ShapeModel ();
	m_nccMatchModel = match::nccMatch::NccModel ();
	m_iShapeMatchLevelsUsed = m_iNccMatchLevelsUsed = 0;
	m_dShapeMatchLearnMs = m_dNccMatchLearnMs = -1.0;
	m_bShowResult = FALSE;
	m_vecSingleTargetData.clear ();

	// 模板换了：特征点叠加和参数签名一起作废，等重建后再显示。
	m_bShowTemplatePoints = false;
	m_strSigShapeModel.Empty ();
	m_strSigShapeMatchModel.Empty ();
	m_strSigNccMatchModel.Empty ();
	m_strSigNccModel.Empty ();

	CRect rectDst;
	::GetWindowRect (GetDlgItem (IDC_STATIC_DST_VIEW)->m_hWnd, rectDst);
	double dScaleX = rectDst.Width () / (double)m_matDst.cols;
	double dScaleY = rectDst.Height () / (double)m_matDst.rows;
	// 换了模板就复位视图缩放：先按"完整显示"的比例
	m_dDstFitScale = std::max (1e-6, min (dScaleX, dScaleY));
	m_dDstScale = m_dDstFitScale;
	m_ptDstOrigin = cv::Point2d (0, 0);
	m_bDstPanning = false;
	RefreshDstView ();
	CString strSize;
	strSize.Format (L"%s : %d X %d", m_strLanDstImageSize, m_matDst.cols, m_matDst.rows);
	m_statusBar.SetPaneText (2, strSize);
}
double g_dCompensationX = 0;//補償ScrollBar取整數造成的誤差
double g_dCompensationY = 0;
#define BAR_SIZE 100
BOOL CMatchToolDlg::OnMouseWheel (UINT nFlags, short zDelta, CPoint pt)
{
	// 滚轮在模板视图上：缩放模板；其它位置仍然缩放原图
	if (!m_matDst.empty () && zDelta != 0)
	{
		CRect rcDst;
		GetDlgItem (IDC_STATIC_DST_VIEW)->GetWindowRect (&rcDst);
		if (rcDst.PtInRect (pt))
		{
			ZoomDstView (pt, zDelta);
			return TRUE;
		}
	}

	POINT pointCursor;
	GetCursorPos (&pointCursor);
	ScreenToClient (&pointCursor);
	//check the wheel is forward or backward
	if (zDelta > 0)
	{
		if (m_iScaleTimes == MAX_SCALE_TIMES)
			return TRUE;
		else
			m_iScaleTimes++;
	}
	if (zDelta < 0)
	{
		if (m_iScaleTimes == MIN_SCALE_TIMES)
			return TRUE;
		else
			m_iScaleTimes--;
	}
	CRect rect;
	//GetWindowRect (rect);
	GetDlgItem (IDC_STATIC_SRC_VIEW)->GetWindowRect (rect);//重要

	if (m_iScaleTimes == 0)
		g_dCompensationX = g_dCompensationY = 0;

	int iMouseOffsetX = pt.x - (rect.left + 1);
	int iMouseOffsetY = pt.y - (rect.top + 1);

	//compensationXY is value for slight error in every calculating process
	double dPixelX = (m_hScrollBar.GetScrollPos () + iMouseOffsetX + g_dCompensationX) / m_dNewScale;
	double dPixelY = (m_vScrollBar.GetScrollPos () + iMouseOffsetY + g_dCompensationY) / m_dNewScale;


	m_dNewScale = m_dSrcScale * pow (SCALE_RATIO, m_iScaleTimes);

	if (m_iScaleTimes != 0)
	{
		int iWidth = m_matSrc.cols;
		int iHeight = m_matSrc.rows;

		//every time calculating a new scale, change the horizontal&vertical bars' range
		m_hScrollBar.SetScrollRange (0, int (m_dNewScale * iWidth - m_dSrcScale * iWidth) - 1 + BAR_SIZE);
		m_vScrollBar.SetScrollRange (0, int (m_dNewScale * iHeight - m_dSrcScale * iHeight) - 1 + BAR_SIZE);
		int iBarPosX = int (dPixelX * m_dNewScale - iMouseOffsetX + 0.5);
		m_hScrollBar.SetScrollPos (iBarPosX);
		m_hScrollBar.ShowWindow (SW_SHOW);
		//recorde the slight error, and compensate it next time
		g_dCompensationX = -iBarPosX + (dPixelX * m_dNewScale - iMouseOffsetX);

		int iBarPosY = int (dPixelY * m_dNewScale - iMouseOffsetY + 0.5);
		m_vScrollBar.SetScrollPos (iBarPosY);
		m_vScrollBar.ShowWindow (SW_SHOW);
		g_dCompensationY = -iBarPosY + (dPixelY * m_dNewScale - iMouseOffsetY);

		//scroll bar size
		SCROLLINFO infoH;
		infoH.cbSize = sizeof (SCROLLINFO);
		infoH.fMask = SIF_PAGE;
		infoH.nPage = BAR_SIZE;
		m_hScrollBar.SetScrollInfo (&infoH);

		SCROLLINFO infoV;
		infoV.cbSize = sizeof (SCROLLINFO);
		infoV.fMask = SIF_PAGE;
		infoV.nPage = BAR_SIZE;
		m_vScrollBar.SetScrollInfo (&infoV);
		//scroll bar size

	}
	else
	{
		m_hScrollBar.SetScrollPos (0);
		m_hScrollBar.ShowWindow (SW_HIDE);
		m_vScrollBar.SetScrollPos (0);
		m_vScrollBar.ShowWindow (SW_HIDE);
	}
	//because scale is changed, refresh image
	RefreshSrcView ();
	return CDialogEx::OnMouseWheel (nFlags, zDelta, pt);
}


void CMatchToolDlg::OnHScroll (UINT nSBCode, UINT nPos, CScrollBar* pScrollBar)
{
	// TODO: 在此加入您的訊息處理常式程式碼和 (或) 呼叫預設值
	if (pScrollBar == (CScrollBar*)GetDlgItem (IDC_SCROLLBAR_H) && !m_matSrc.empty ())
	{
		
		BOOL bEnd = FALSE;
		int iWidth = m_matSrc.cols, iHeight = m_matSrc.rows;

		int iCurPos = pScrollBar->GetScrollPos ();
		int iPageLeftRightStep = int (m_dSrcScale * iWidth);
		switch (nSBCode)
		{
		case SB_THUMBPOSITION:
			iCurPos = nPos;
			break;
		case SB_LINEUP:
			iCurPos--;
			break;
		case SB_LINEDOWN:
			iCurPos++;
			break;
		case SB_TOP:
			iCurPos = 0;
			break;
		case SB_BOTTOM:
			iCurPos = pScrollBar->GetScrollLimit ();
			break;
		case SB_THUMBTRACK:
			iCurPos = nPos;
			break;
		case SB_PAGELEFT:
			iCurPos -= iPageLeftRightStep;
			if (iCurPos < 0)
				iCurPos = 0;
			break;
		case SB_PAGERIGHT:
			iCurPos += iPageLeftRightStep;
			if (iCurPos > pScrollBar->GetScrollLimit ())
				iCurPos = pScrollBar->GetScrollLimit ();
			break;
		case SB_ENDSCROLL:
			bEnd = 1;
			break;
		}
		pScrollBar->SetScrollPos (iCurPos);
		//if (bEnd)
			RefreshSrcView ();

	}
	CDialogEx::OnHScroll (nSBCode, nPos, pScrollBar);
}


void CMatchToolDlg::OnVScroll (UINT nSBCode, UINT nPos, CScrollBar* pScrollBar)
{
	// TODO: 在此加入您的訊息處理常式程式碼和 (或) 呼叫預設值
	if (pScrollBar == (CScrollBar*)GetDlgItem (IDC_SCROLLBAR_V) && !m_matSrc.empty ())
	{
		BOOL bEnd = FALSE;
		int iWidth = m_matSrc.cols, iHeight = m_matSrc.rows;

		int iCurPos = pScrollBar->GetScrollPos ();
		int iPageUpDownStep = int (m_dSrcScale * iHeight);
		switch (nSBCode)
		{
		case SB_THUMBPOSITION:
			iCurPos = nPos;
			break;
		case SB_LINEUP:
			iCurPos--;
			break;
		case SB_LINEDOWN:
			iCurPos++;
			break;
		case SB_TOP:
			iCurPos = 0;
			break;
		case SB_BOTTOM:
			iCurPos = pScrollBar->GetScrollLimit ();
			break;
		case SB_THUMBTRACK:
			iCurPos = nPos;
			break;
		case SB_PAGEDOWN:
			iCurPos += iPageUpDownStep;
			if (iCurPos > pScrollBar->GetScrollLimit ())
				iCurPos = pScrollBar->GetScrollLimit ();
			break;
		case SB_PAGEUP:
			iCurPos -= iPageUpDownStep;
			if (iCurPos < 0)
				iCurPos = 0;
			break;
		case SB_ENDSCROLL:
			bEnd = 1;;
			break;
		}
		pScrollBar->SetScrollPos (iCurPos);
		if (bEnd)
			RefreshSrcView ();
	}
	
	CDialogEx::OnVScroll (nSBCode, nPos, pScrollBar);
}


void CMatchToolDlg::OnSize (UINT nType, int cx, int cy)
{
	CDialogEx::OnSize (nType, cx, cy);

	// TODO: 在此加入您的訊息處理常式程式碼

	if (m_listRect.GetCount () > 0)
	{
		CRect rectDlgNow;
		GetWindowRect (&rectDlgNow);//獲得當前對話框的坐標
		//
		CRect rectState;
		m_statusBar.GetWindowRect (rectState);
		rectDlgNow = CRect (rectDlgNow.TopLeft (), CSize (rectDlgNow.Width (), rectDlgNow.Height () - rectState.Height () * 2));
		//
		POSITION mp = m_listRect.GetHeadPosition ();//取得存儲在鍊錶中的頭元素，其實就是前邊的對話框坐標
		CRect rectDlgSaved;
		rectDlgSaved = m_listRect.GetNext (mp);
		ScreenToClient (rectDlgNow);
		float fRateScaleX = (float)(rectDlgNow.right - rectDlgNow.left) / (rectDlgSaved.right - rectDlgSaved.left);//拖拉後的窗口大小與原來窗口大小的比例
		float fRateScaleY = (float)(rectDlgNow.bottom - rectDlgNow.top) / (rectDlgSaved.bottom - rectDlgSaved.top);
		ClientToScreen (rectDlgNow);
		CRect rectChildSaved;
		CWnd *pWndChild = GetWindow (GW_CHILD);

		while (pWndChild)
		{
			rectChildSaved = m_listRect.GetNext (mp);
			rectChildSaved.left = rectDlgNow.left + (int)((rectChildSaved.left - rectDlgSaved.left) * fRateScaleX);
			rectChildSaved.top = rectDlgNow.top + (int)((rectChildSaved.top - rectDlgSaved.top) * fRateScaleY);


			rectChildSaved.right = rectDlgNow.right + (int)((rectChildSaved.right - rectDlgSaved.right) * fRateScaleX);
			rectChildSaved.bottom = rectDlgNow.bottom + (int)((rectChildSaved.bottom - rectDlgSaved.bottom) * fRateScaleY);
			ScreenToClient (rectChildSaved);
			pWndChild->MoveWindow (rectChildSaved);
			pWndChild = pWndChild->GetNextWindow ();
		}
		//
		for (int i = 0 ; i < 3 ; i++)
		{
			HWND hWnd = i == 0 ? m_hScrollBar.m_hWnd :
				i == 1 ? m_vScrollBar.m_hWnd : m_statusBar.m_hWnd;
			CWnd* pWnd = CWnd::FromHandle (hWnd);
						 
			rectChildSaved = m_listRect.GetNext (mp);
			rectChildSaved.left = rectDlgNow.left + (int)((rectChildSaved.left - rectDlgSaved.left) * fRateScaleX);
			rectChildSaved.top = rectDlgNow.top + (int)((rectChildSaved.top - rectDlgSaved.top) * fRateScaleY);
			rectChildSaved.right = rectDlgNow.right + (int)((rectChildSaved.right - rectDlgSaved.right) * fRateScaleX);
			rectChildSaved.bottom = rectDlgNow.bottom + (int)((rectChildSaved.bottom - rectDlgSaved.bottom) * fRateScaleY);
			ScreenToClient (rectChildSaved);
			pWnd->MoveWindow (rectChildSaved);
			if (i == 2)
			{
				m_statusBar.GetClientRect (&rectState);
				GetClientRect (rectDlgNow);
				m_statusBar.MoveWindow (0, rectDlgNow.bottom - rectState.Height (), rectDlgNow.right, rectState.Height ());
			}
		}
		

	}

	Invalidate (); //強制重繪窗口

}



HBRUSH CMatchToolDlg::OnCtlColor (CDC* pDC, CWnd* pWnd, UINT nCtlColor)
{
	HBRUSH hbr = CDialogEx::OnCtlColor (pDC, pWnd, nCtlColor);

	// TODO:  在此變更 DC 的任何屬性
	if (pWnd->GetDlgCtrlID () == IDC_STATIC_MAX_POS)
	{
		
	}
	// TODO:  如果預設值並非想要的，則傳回不同的筆刷
	return hbr;
}


void CMatchToolDlg::OnLvnKeydownListMsg (NMHDR *pNMHDR, LRESULT *pResult)
{
	LPNMLVKEYDOWN pLVKeyDow = reinterpret_cast<LPNMLVKEYDOWN>(pNMHDR);
	// TODO: 在此加入控制項告知處理常式程式碼
	//Ctrl+C+V
	if ((::GetKeyState (VK_CONTROL) & 0x8000) && (pLVKeyDow->wVKey == 'C' || pLVKeyDow->wVKey == 'c'))
	{
		int iItemCount = m_listMsg.GetItemCount ();
		CString strAllText, strText;
		for (int i = 0 ; i < iItemCount ; i++)
		{
			for (int j = 0 ; j < 5 ; j++)
			{
				strText = m_listMsg.GetItemText (i, j);
				strAllText.Append (strText + L"\t");
			}
			strAllText += L"\n";
		}
		if (OpenClipboard ())
		{
			EmptyClipboard ();
			TCHAR* pszData;
			HGLOBAL hClipboardData = GlobalAlloc (GMEM_DDESHARE, (strAllText.GetLength () + 1) * sizeof (TCHAR));
			if (hClipboardData)
			{
				pszData = (TCHAR*)GlobalLock (hClipboardData);
				_tcscpy (pszData, strAllText);
				GlobalUnlock (hClipboardData);
				SetClipboardData (CF_UNICODETEXT, hClipboardData);//根据相应的数据选择第一个参数，（CF_TEXT）  
			}
			CloseClipboard ();
		}
	}
	*pResult = 0;
}
void CMatchToolDlg::OnPaint ()
{
	if (IsIconic())
	{
		CPaintDC dc(this); // 繪製的裝置內容

		SendMessage(WM_ICONERASEBKGND, reinterpret_cast<WPARAM>(dc.GetSafeHdc()), 0);

		// 將圖示置中於用戶端矩形
		int cxIcon = GetSystemMetrics(SM_CXICON);
		int cyIcon = GetSystemMetrics(SM_CYICON);
		CRect rect;
		GetClientRect(&rect);
		int x = (rect.Width() - cxIcon + 1) / 2;
		int y = (rect.Height() - cyIcon + 1) / 2;

		// 描繪圖示
		dc.DrawIcon(x, y, m_hIcon);
	}
	else
	{
		//CDialogEx::OnPaint();
	}

	//呼叫CDialogEx::OnPaint()在視窗拖出畫面時會閃爍 & OpenCV的window會被蓋掉
	//螢幕尺寸
	int iW = GetSystemMetrics (SM_CXFULLSCREEN);
	int iH = GetSystemMetrics (SM_CYFULLSCREEN);

	CRect rect;
	::GetWindowRect (GetDlgItem (IDC_STATIC_SRC_VIEW)->m_hWnd, rect);
	ScreenToClient (rect);
	//將背景繪製上白色網格
	CBrush brush (HS_DIAGCROSS, RGB (200, 200, 200));
	CPaintDC dc (this); // 繪製的裝置內容
	dc.FillRect (CRect (rect.left + 1, rect.top + 1, rect.right, rect.bottom), &brush);


	//Tracker
	//RefreshSrcView ();

	
}
void MouseCall (int event, int x, int y, int flag, void* pUserData)
{
	CMatchToolDlg* pDlg = (CMatchToolDlg*)pUserData;

	if (event == EVENT_MOUSEMOVE)
	{
		int iX = int ((x + pDlg->m_hScrollBar.GetScrollPos ()) / pDlg->m_dNewScale);
		int iY = int ((y + pDlg->m_vScrollBar.GetScrollPos ()) / pDlg->m_dNewScale);
		CString strPos;
		strPos.Format (L"%s : %d, %d", pDlg->m_strLanPixelPos, iX, iY);
		pDlg->m_statusBar.SetPaneText (3, strPos);
	}
	//Tracker
	HWND hWnd = (HWND)cvGetWindowHandle ("SrcView");
	CWnd* pWndView = CWnd::FromHandle (hWnd);
	CDC* pDC = pWndView->GetDC ();
	if (event == EVENT_LBUTTONDOWN)
	{

	}
	pWndView->ReleaseDC (pDC);
	pDlg->OnSrcViewMouse (event, x, y);
}

void DstMouseCall (int event, int x, int y, int flag, void* pUserData)
{
	CMatchToolDlg* pDlg = (CMatchToolDlg*)pUserData;
	pDlg->OnDstViewMouse (event, x, y);
}


void CMatchToolDlg::OnBnClickedButtonChangeToleranceMode ()
{
	m_bToleranceRange = !m_bToleranceRange;

	if (m_bToleranceRange)
	{
		GetDlgItem (IDC_BUTTON_CHANGE_TOLERANCE_MODE)->SetWindowText (L"↑");
		GetDlgItem (IDC_EDIT_TOLERANCE_ANGLE)->EnableWindow (FALSE);
		GetDlgItem (IDC_EDIT_TOLERANCE1)->EnableWindow (TRUE);
		GetDlgItem (IDC_EDIT_TOLERANCE2)->EnableWindow (TRUE);
		GetDlgItem (IDC_EDIT_TOLERANCE3)->EnableWindow (TRUE);
		GetDlgItem (IDC_EDIT_TOLERANCE4)->EnableWindow (TRUE);
	}
	else
	{
		GetDlgItem (IDC_BUTTON_CHANGE_TOLERANCE_MODE)->SetWindowText (L"↓");
		GetDlgItem (IDC_EDIT_TOLERANCE1)->EnableWindow (FALSE);
		GetDlgItem (IDC_EDIT_TOLERANCE2)->EnableWindow (FALSE);
		GetDlgItem (IDC_EDIT_TOLERANCE3)->EnableWindow (FALSE);
		GetDlgItem (IDC_EDIT_TOLERANCE4)->EnableWindow (FALSE);
		GetDlgItem (IDC_EDIT_TOLERANCE_ANGLE)->EnableWindow (TRUE);

	}
	
}




// 演算法切換（NCC / Shape）
// 只切換執行時走哪條路徑；兩套模型各自保留自己的句柄，切回來不用重新建模。
// 注意部分參數只對一套有效：Min Reduce Area / SIMD / Debug / 反轉 只影響 NCC，
// 形狀匹配用不到（形狀側的層數由 NumLevels 自動決定）。
// 四套算法的参数各管各的：Shape 的层数/步长/对比度/抽稀只对两种 Shape 生效；
// Min Reduce Area / Debug / SIMD / 取反只对老 NCC 内核生效；nccMatch 用自动参数。
void CMatchToolDlg::UpdateAlgoEnabledState ()
{
	const BOOL bShape = (m_iAlgo == 1 || m_iAlgo == 2);
	const BOOL bOldNcc = (m_iAlgo == 0);

	const UINT aShapeOnly[] = {
		IDC_EDIT_SHAPE_LEVELS, IDC_EDIT_SHAPE_STEP, IDC_EDIT_SHAPE_CONTRAST,
		IDC_EDIT_SHAPE_MINCONTRAST, IDC_COMBO_SHAPE_REDUCTION,
		IDC_EDIT_SHAPE_SEARCHLEVEL,
	};
	for (int i = 0; i < _countof (aShapeOnly); ++i)
	{
		if (CWnd* pWnd = GetDlgItem (aShapeOnly[i]))
			pWnd->EnableWindow (bShape);
	}

	const UINT aNccOnly[] = {
		IDC_EDIT_MIN_REDUCE_AREA, IDC_CHECK_DEBUG, IDC_CHECK_SIMD, IDC_CHECK_BITWISE_NOT,
	};
	const BOOL bHalconSearch = (m_iAlgo == 2 || m_iAlgo == 3);
	const UINT aSearchOnly[] = {
		IDC_STATIC_SUBPIXEL, IDC_COMBO_SUBPIXEL, IDC_STATIC_METRIC, IDC_COMBO_METRIC,
	};
	for (int i = 0; i < _countof (aSearchOnly); ++i)
	{
		if (CWnd* pWnd = GetDlgItem (aSearchOnly[i]))
			pWnd->EnableWindow (bHalconSearch);
	}
	for (int i = 0; i < _countof (aNccOnly); ++i)
	{
		if (CWnd* pWnd = GetDlgItem (aNccOnly[i]))
			pWnd->EnableWindow (bOldNcc);
	}

	UpdateScaleEnabledState ();
	UpdateMaskControls ();
}

void CMatchToolDlg::OnCbnSelchangeComboAlgo ()
{
	m_iAlgo = m_cbAlgo.GetCurSel ();
	if (m_iAlgo < 0)
		m_iAlgo = 0;
	m_statusBar.SetPaneText (0, CString (L"Algorithm: ") + AlgoName ());
	m_bShowResult = FALSE;
	UpdateAlgoEnabledState ();
	if (m_tabParam.GetSafeHwnd ())
	{
		// 非 mask 算法时自动回到 Basic 页，避免停在已置灰的 Mask 页。
		int page = m_tabParam.GetCurSel ();
		if (m_iAlgo != 2 && m_iAlgo != 3 && page == 3)
			page = 0;
		ShowParamPage (page);
	}

	// 模型是在载入模板图时建的（LearnPattern），切换算法不会建。
	// 这里就地补建一次，否则切过去以后 Execute 会因为"没有模型"直接返回，
	// 界面上既没有结果也没有耗时，看起来像坏了。
	if (!m_matDst.empty ())
	{
		bool bNeedLearn = false;
		if (m_iAlgo == 0)
			bNeedLearn = (m_nccModel == match::kInvalidNccModelID);
		else if (m_iAlgo == 1)
			bNeedLearn = (m_shapeModel == match::kInvalidModelID);
		else if (m_iAlgo == 2)
			bNeedLearn = m_shapeMatchModel.levels.empty ();
		else
			bNeedLearn = m_nccMatchModel.levels.empty ();
		if (bNeedLearn)
			LearnPattern ();
	}
	// 上一个算法的特征点是按它的模型画的，切走后不能继续留在模板图上。
	if (!m_matDst.empty ())
	{
		m_bShowTemplatePoints = false;
		RefreshDstView (false);
	}
	RefreshSrcView ();
}

void CMatchToolDlg::OnCbnSelchangeComboLan ()
{
	int iSel = m_cbLanSelect.GetCurSel ();
	CString strLan;
	m_cbLanSelect.GetLBText (iSel, strLan);
	ChangeLanguage (strLan);
}
