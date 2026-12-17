// In the header as a global variable
bool firstRun = true;
// In the reset function
firstRun = true;
// In the run function
if(!firstRun)
{
  switch_phase();
}
firstRun = false;
return mc_control::MCController::run();
