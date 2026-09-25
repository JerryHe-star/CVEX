
// MatchToolDlg.cpp: 實作檔案
//

#include "pch.h"
#include "framework.h"
#include "MatchTool.h"
#include "MatchToolDlg.h"
#include <chrono>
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

#define MAX_SCALE_TIMES 10
#define MIN_SCALE_TIMES 0
#define SCALE_RATIO 1.25

#define FONT_SIZE 115
// 動態建立的演算法下拉框（不在 .rc 裡註冊，ID 取一個未被佔用的值）
#ifndef IDC_COMBO_ALGO
#define IDC_COMBO_ALGO 1040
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
	, m_iMaxPos (70)
	, m_dMaxOverlap (0)
	, m_dScore (0.5)
	, m_dToleranceAngle (0)
	, m_iMinReduceArea (256)
	, m_bDebugMode (FALSE)
	, m_dTolerance1 (40)
	, m_dTolerance2 (60)
	, m_dTolerance3 (-110)
	, m_dTolerance4 (-100)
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
	m_bToleranceRange = FALSE;
}

void CMatchToolDlg::DoDataExchange(CDataExchange* pDX)
{
	CDialogEx::DoDataExchange (pDX);
	DDX_Text (pDX, IDC_EDIT_MAX_POS, m_iMaxPos);
	DDV_MinMaxInt (pDX, m_iMaxPos, 1, 200);
	DDX_Text (pDX, IDC_EDIT_MAX_OVERLAP, m_dMaxOverlap);
	DDV_MinMaxDouble (pDX, m_dMaxOverlap, 0, 0.8);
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
END_MESSAGE_MAP()


// CMatchToolDlg 訊息處理常式

BOOL CMatchToolDlg::OnInitDialog()
{
	CDialogEx::OnInitDialog();
	// 設定此對話方塊的圖示。當應用程式的主視窗不是對話方塊時，
	// 框架會自動從事此作業
	SetIcon(m_hIcon, TRUE);			// 設定大圖示
	SetIcon(m_hIcon, FALSE);		// 設定小圖示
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
	// 第一格显示耗时："Execution Time : 1093 ms" / "执行时间 : 1093 ms"，
	// 150px 会截断，放到 240px
	m_statusBar.SetPaneInfo (0, indicators[0], SBPS_NOBORDERS, 240);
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
	//比對角度範圍設定
	GetDlgItem (IDC_EDIT_TOLERANCE1)->EnableWindow (FALSE);
	GetDlgItem (IDC_EDIT_TOLERANCE2)->EnableWindow (FALSE);
	GetDlgItem (IDC_EDIT_TOLERANCE3)->EnableWindow (FALSE);
	GetDlgItem (IDC_EDIT_TOLERANCE4)->EnableWindow (FALSE);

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
		m_cbAlgo.AddString (L"NCC");
		m_cbAlgo.AddString (L"Shape (Linemod)");
		m_cbAlgo.SetCurSel (0);
		m_cbAlgo.SetFont (&m_font);
		m_iAlgo = 0;
	}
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
	CString szFilter = L"|Bitmap Files(*.bmp)|*.bmpJPG Files (*.jpg)|*.jpg|All Files(*.*)|*.*||";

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
void CMatchToolDlg::RefreshDstView ()
{
	HWND hWnd = (HWND)cvGetWindowHandle ("DstView");
	if (!hWnd || m_matDst.empty ())
		return;
	CWnd* pWnd = CWnd::FromHandle (hWnd);
	CDC* dc = pWnd->GetDC ();
	CRect rect;
	//將背景繪製上白色網格
	CBrush brush (HS_DIAGCROSS, RGB (200, 200, 200));
	::GetWindowRect (GetDlgItem (IDC_STATIC_DST_VIEW)->m_hWnd, rect);
	ScreenToClient (rect);
	dc->FillRect (CRect (0, 0, rect.Width (), rect.Height ()), &brush);
	

	Mat matResize;
	Size size (int (m_dDstScale * m_matDst.cols), int (m_dDstScale * m_matDst.rows));
	resize (m_matDst, matResize, size);
	imshow ("DstView", matResize);
	resizeWindow ("DstView", size.width, size.height);

	::ShowWindow (hWnd, SW_SHOW);
	LearnPattern ();
	pWnd->ReleaseDC (dc);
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
// 形状匹配的结果换算成与 NCC 相同的结构（四角点 + 参考点），供统一显示。
// corners 顺序：左上、右上、右下、左下（与 match::NccMatch 一致）
static match::NccMatch BuildShapeResult (double dRow, double dCol, double dAngleDeg,
	double dScore, int iTemplW, int iTemplH)
{
	match::NccMatch res;
	res.row = dRow;
	res.column = dCol;
	res.angle_deg = dAngleDeg;
	res.score = dScore;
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

void CMatchToolDlg::LearnPattern ()
{
	UpdateData (1);
	if (m_matDst.empty ())
		return;

	m_strAlgoHint = L"";

	// 控件与文档状态只能在 UI 执行绪读取。两套算法都走 match 命名空间下的
	// 朴素类型接口（cv::Mat / double / int），不需要 HALCON，也没有 HObject/HTuple。
	try
	{
		if (m_iAlgo == 1)
		{
			// ---- 形状匹配（Linemod）----
			if (m_shapeModel != match::kInvalidModelID)
			{
				match::ClearShapeModel (m_shapeModel);
				m_shapeModel = match::kInvalidModelID;
			}
			// 训练角度范围取满一圈；步长 1 度（界面没有这个控件，取兼顾速度与精度的常用值）
			try
			{
				match::CreateShapeModel (m_matDst, /*NumLevels*/0,
					-match::ncc::kPi, 2.0 * match::ncc::kPi, match::deg2rad (1.0),
					"auto", "use_polarity", /*Contrast auto*/0.0, /*MinContrast auto*/0.0,
					&m_shapeModel);
			}
			catch (const std::exception&)
			{
				// 小块或低对比度的模板在默认阈值下可能选不出特征点（核心要求每层 >4 个）。
				// 这里降到 Contrast=20 再试一次；仍然失败就把错误抛给上层去提示，
				// 错误信息里带模板尺寸与层数，便于判断是不是模板本身太小。
				match::CreateShapeModel (m_matDst, /*NumLevels*/0,
					-match::ncc::kPi, 2.0 * match::ncc::kPi, match::deg2rad (1.0),
					"auto", "use_polarity", /*Contrast*/20.0, /*MinContrast auto*/0.0,
					&m_shapeModel);
				m_strAlgoHint = L"（已自动降低对比度阈值）";
			}
		}
		else
		{
			// ---- NCC ----
			if (m_nccModel != match::kInvalidNccModelID)
			{
				match::ClearNccModel (m_nccModel);
				m_nccModel = match::kInvalidNccModelID;
			}
			match::CreateNccModel (m_matDst, /*NumLevels*/0,
				-match::ncc::kPi, 2.0 * match::ncc::kPi, /*AngleStep auto*/0.0,
				"use_polarity", &m_nccModel, m_iMinReduceArea);
		}
	}
	catch (const std::exception& e)
	{
		CString strMsg;
		strMsg.Format (L"建模失败：%S", e.what ());
		AfxMessageBox (strMsg);
	}

	// 建模结果反映到状态栏（含"降对比度重试"的提示，不做静默兜底）
	CString strPane;
	strPane.Format (L"Algorithm: %s %s", m_iAlgo == 1 ? L"Shape (Linemod)" : L"NCC",
		(LPCTSTR)m_strAlgoHint);
	m_statusBar.SetPaneText (0, strPane);
}

void CMatchToolDlg::OnLoadDst ()
{
	CString szFilter = L"|Bitmap Files(*.bmp)|*.bmpJPG Files (*.jpg)|*.jpg|All Files(*.*)|*.*||";

	//以Dialog方式開啟檔案
	CFileDialog fd (true, NULL, NULL, OFN_HIDEREADONLY, szFilter, NULL);

	if (fd.DoModal () == IDOK)  //按下OK
	{
		//開啟檔案成功
		CString szFileName = fd.GetPathName (); //取得開啟檔案的全名(包含路徑)

		USES_CONVERSION;

		m_matDst = Read_TCHAR (szFileName.GetBuffer ());
		szFileName.ReleaseBuffer ();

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
	if (m_iAlgo == 1 ? (m_shapeModel == match::kInvalidModelID)
		: (m_nccModel == match::kInvalidNccModelID))
	{
		AfxMessageBox (L"当前算法还没有建立模型：请点 Execute 前先执行一次 Learn，"
			L"或重新载入一次模板图");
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

	const bool bSubPixel = (m_bSubPixel.GetCheck () != FALSE);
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
					/*NumLevels*/0, /*Greediness*/0.0,
					&vecRow, &vecCol, &vecAngle, &vecScore);
				for (size_t i = 0; i < vecRow.size (); i++)
					m_vecSingleTargetData.push_back (BuildShapeResult (
						vecRow[i], vecCol[i], match::rad2deg (vecAngle[i]), vecScore[i],
						iTemplW, iTemplH));
			}
			// 两段区间按分数合并后截断（各段内部的重叠抑制由单次调用负责，
			// 这里不再做跨区间的抑制）
			std::stable_sort (m_vecSingleTargetData.begin (), m_vecSingleTargetData.end (),
				[] (const match::NccMatch& a, const match::NccMatch& b) { return a.score > b.score; });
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
	m_strExecureTime.Format (L"%s : %d ms", m_strLanExecutionTime, (int)dElapsedMs);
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
	CRect rectDst;
	::GetWindowRect (GetDlgItem (IDC_STATIC_DST_VIEW)->m_hWnd, rectDst);
	double dScaleX = rectDst.Width () / (double)m_matDst.cols;
	double dScaleY = rectDst.Height () / (double)m_matDst.rows;
	m_dDstScale = min (dScaleX, dScaleY);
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
void CMatchToolDlg::OnCbnSelchangeComboAlgo ()
{
	m_iAlgo = m_cbAlgo.GetCurSel ();
	if (m_iAlgo < 0)
		m_iAlgo = 0;
	m_statusBar.SetPaneText (0, m_iAlgo == 1 ? L"Algorithm: Shape (Linemod)" : L"Algorithm: NCC");
	m_bShowResult = FALSE;

	// 模型是在载入模板图时建的（LearnPattern），切换算法不会建。
	// 这里就地补建一次，否则切过去以后 Execute 会因为"没有模型"直接返回，
	// 界面上既没有结果也没有耗时，看起来像坏了。
	if (!m_matDst.empty ())
	{
		const bool bNeedLearn = (m_iAlgo == 1) ? (m_shapeModel == match::kInvalidModelID)
											   : (m_nccModel == match::kInvalidNccModelID);
		if (bNeedLearn)
			LearnPattern ();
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
