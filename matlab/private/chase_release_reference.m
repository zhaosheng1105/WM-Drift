function lambda=chase_release_reference(selected,step,settings)
% Hold the correction, then return to the nominal reference inside the model horizon.
holdWeight=max(0,min(1,(settings.releaseEnd+1-step)/(settings.releaseEnd+1-settings.holdSteps)));
lambda=1+holdWeight*(selected-1);
end
