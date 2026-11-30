function recalculate_and_draw(app)

d = uiprogressdlg(app.figure1, 'Title', 'Please wait', 'Message', 'Solving model...');
drawnow;

%% Draw YMD and update results panel
draw_YMD(app);

%DOE(app)

close(d);
end
