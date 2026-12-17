// ヘッダーファイル（.h）内にグローバル変数として
bool firstRun = true;
// reset() 関数内
firstRun = true;
// run() 関数内
if(!firstRun)
{
  switch_phase();
}
firstRun = false;
return mc_control::MCController::run();
